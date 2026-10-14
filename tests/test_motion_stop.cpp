#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>

#include <LocomanipController/MotionScaleRequest.h>
#include <LocomanipController/MotionStopTrajectory.h>
#include <TrajColl/BangBangInterpolator.h>
#include <TrajColl/CubicInterpolator.h>

void require(bool condition)
{
  if(!condition) throw std::runtime_error("motion stop trajectory contract failed");
}

int main()
{
  LMC::MotionScaleRequest request;
  for(int i = 0; i < 30000; ++i)
  {
    const double noise = i % 20 == 0 ? 0.75 : 1.0;
    require(request.update(noise, i * 0.002) == 1.0);
  }
  request.reset();
  std::mt19937 generator(42);
  std::normal_distribution<double> exploration(0.02, 0.1);
  double noisyRequest = 1.0;
  for(int i = 0; i < 30000; ++i)
  {
    if(i % 10 == 0) noisyRequest = 1.0 - std::clamp(exploration(generator), 0.0, 0.9);
    require(request.update(noisyRequest, i * 0.002) == 1.0);
  }
  request.reset();
  for(int i = 0; i < 1000; ++i) request.update(0.5, i * 0.002);
  require(request.target() == 0.5);
  request.protectUntil(5.0);
  for(int i = 1000; i < 2500; ++i) require(request.update(1.0, i * 0.002) == 0.5);
  require(request.update(1.0, 5.0) == 1.0);
  request.protectUntil(100.0);
  require(request.update(0.0, 5.002) == 0.0);
  request.resumeTo(1.0, 5.004);
  require(request.target() == 1.0);
  request.reset();
  require(request.target() == 1.0);
  require(request.delay(0.0) == 0.0);

  for(double scale : {-1.0, 1.1, std::numeric_limits<double>::quiet_NaN()})
  {
    bool rejected = false;
    try
    {
      LMC::normalizedMotionScale(scale);
    }
    catch(const std::invalid_argument &)
    {
      rejected = true;
    }
    require(rejected);
  }
  TrajColl::CubicInterpolator<sva::PTransformd, sva::MotionVecd> source;
  source.appendPoint({0.0, sva::PTransformd::Identity()});
  source.appendPoint({30.0, sva::PTransformd(Eigen::Vector3d(1.0, 0.0, 0.0))});
  source.calcCoeff();
  LMC::MotionStopTrajectory stopped(source, 10.0, 1.0);
  require((stopped(10.0).translation() - source(10.0).translation()).norm() < 1e-12);
  require((stopped.derivative(10.0).vector() - source.derivative(10.0).vector()).norm() < 1e-12);
  require(std::abs(stopped.sourceTime(11.0) - 10.5) < 1e-12);
  require(stopped.derivative(11.0).vector().norm() == 0.0);
  require(stopped.derivative(100.0).vector().norm() == 0.0);
  require((stopped(100.0).translation() - stopped(11.0).translation()).norm() == 0.0);
  require((stopped.derivative(10.5).vector() - 0.5 * source.derivative(stopped.sourceTime(10.5)).vector()).norm()
          < 1e-12);
  for(double time = 10.0; time < 11.0; time += 0.01)
  {
    const double step = 1e-5;
    const auto numerical = (stopped(time + step).translation() - stopped(time).translation()) / step;
    require((numerical - stopped.derivative(time).linear()).norm() < 1e-5);
  }
  bool rejected = false;
  try
  {
    LMC::MotionStopTrajectory invalid(source, 10.0, 0.0);
  }
  catch(const std::invalid_argument &)
  {
    rejected = true;
  }
  require(rejected);
  const auto held = stopped(11.0);
  const double fraction = 1.0 - held.translation().x();
  const double duration = LMC::motionRestartDuration(19.5, 30.0, fraction);
  TrajColl::CubicInterpolator<sva::PTransformd, sva::MotionVecd> restarted;
  restarted.appendPoint({0.0, held});
  restarted.appendPoint({duration, source(30.0)});
  restarted.calcCoeff();
  for(double time = 0.0; time <= duration; time += 0.01)
  {
    require(restarted.derivative(time).linear().norm() <= 1.5 / 30.0 + 1e-9);
    require(restarted.derivative(time, 2).linear().norm() <= 6.0 / 900.0 + 1e-9);
  }
  TrajColl::BangBangInterpolator<sva::PTransformd, sva::MotionVecd> bangBang;
  bangBang.appendPoint({0.0, sva::PTransformd::Identity()});
  bangBang.appendPoint({30.0, source(30.0)});
  bangBang.calcCoeff();
  LMC::MotionStopTrajectory bangStop(bangBang, 10.0, 1.0);
  const auto bangHeld = bangStop(11.0);
  const double bangDuration = LMC::motionRestartDuration(19.5, 30.0, 1.0 - bangHeld.translation().x());
  TrajColl::BangBangInterpolator<sva::PTransformd, sva::MotionVecd> bangRestart;
  bangRestart.appendPoint({0.0, bangHeld});
  bangRestart.appendPoint({bangDuration, source(30.0)});
  bangRestart.calcCoeff();
  for(double time = 0.0; time <= bangDuration; time += 0.01)
  {
    require(bangRestart.derivative(time).linear().norm() <= 1.0 / 24.0 + 1e-9);
    require(bangRestart.derivative(time, 2).linear().norm() <= 1.0 / 144.0 + 1e-9);
  }
}
