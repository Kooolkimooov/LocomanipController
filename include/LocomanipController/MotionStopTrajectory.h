#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <SpaceVecAlg/SpaceVecAlg>
#include <TrajColl/Interpolator.h>

namespace LMC
{
inline double normalizedMotionScale(double scale)
{
  if(!std::isfinite(scale) || scale < 0.0 || scale > 1.0)
  {
    throw std::invalid_argument("motion scale must be finite and between zero and one");
  }
  return scale <= 0.05 ? 0.0 : std::max(0.1, scale);
}

inline double motionRestartDuration(double remainingTime, double fullTime, double remainingFraction)
{
  return std::max(remainingTime, fullTime * std::sqrt(std::clamp(remainingFraction, 0.0, 1.0)));
}

class MotionStopTrajectory final : public TrajColl::Interpolator<sva::PTransformd, sva::MotionVecd>
{
public:
  using Base = TrajColl::Interpolator<sva::PTransformd, sva::MotionVecd>;

  MotionStopTrajectory(const Base & source, double start, double duration)
  : source_(source.clone()), start_(start), duration_(duration)
  {
    if(!std::isfinite(duration) || duration <= 0.0)
    {
      throw std::invalid_argument("motion stop duration must be finite and positive");
    }
    points_.emplace(start_, (*source_)(start_));
    points_.emplace(start_ + duration_, (*source_)(sourceTime(start_ + duration_)));
  }

  std::shared_ptr<Base> clone() const override
  {
    return std::make_shared<MotionStopTrajectory>(*this);
  }

  void appendPoint(const std::pair<double, sva::PTransformd> &) override
  {
    throw std::logic_error("a motion stop trajectory is immutable");
  }

  void calcCoeff() override {}

  sva::PTransformd operator()(double time) const override
  {
    return (*source_)(sourceTime(time));
  }

  sva::MotionVecd derivative(double time, int order = 1) const override
  {
    if(time >= start_ + duration_ || sourceTime(time) >= source_->endTime())
    {
      return sva::MotionVecd::Zero();
    }
    if(time <= start_)
    {
      return source_->derivative(time, order);
    }
    const double rate = 1.0 - (time - start_) / duration_;
    if(order == 1)
    {
      return rate * source_->derivative(sourceTime(time), 1);
    }
    if(order == 2)
    {
      return rate * rate * source_->derivative(sourceTime(time), 2)
             - source_->derivative(sourceTime(time), 1) / duration_;
    }
    throw std::invalid_argument("motion stop derivative order must be one or two");
  }

  double sourceTime(double time) const
  {
    if(time <= start_)
    {
      return time;
    }
    const double u = std::clamp((time - start_) / duration_, 0.0, 1.0);
    return std::min(source_->endTime(), start_ + duration_ * (u - 0.5 * u * u));
  }

private:
  std::shared_ptr<Base> source_;
  double start_;
  double duration_;
};
} // namespace LMC
