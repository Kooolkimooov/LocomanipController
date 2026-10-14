#pragma once

#include <algorithm>
#include <cmath>

#include <LocomanipController/MotionStopTrajectory.h>

namespace LMC
{
class MotionScaleRequest
{
public:
  void reset()
  {
    filtered_ = target_ = candidate_ = 1.0;
    lastTime_ = candidateSince_ = readyTime_ = 0.0;
    initialized_ = false;
  }

  double update(double request, double time)
  {
    request = normalizedMotionScale(request);
    if(!std::isfinite(time) || (initialized_ && time < lastTime_))
    {
      throw std::invalid_argument("motion request time must be finite and monotonic");
    }
    const double dt = initialized_ ? time - lastTime_ : 0.0;
    initialized_ = true;
    lastTime_ = time;
    if(request == 0.0)
    {
      filtered_ = target_ = candidate_ = 0.0;
      candidateSince_ = time;
      return target_;
    }
    filtered_ += (1.0 - std::exp(-dt / 0.25)) * (request - filtered_);
    if(std::abs(filtered_ - target_) < 0.1 - 1e-9)
    {
      candidate_ = target_;
      candidateSince_ = time;
      return target_;
    }
    const double next = std::clamp(std::round(filtered_ * 20.0) / 20.0, 0.1, 1.0);
    if(std::abs(next - candidate_) > 1e-9)
    {
      candidate_ = next;
      candidateSince_ = time;
    }
    if(time >= readyTime_ && time - candidateSince_ >= 0.5)
    {
      target_ = candidate_;
    }
    return target_;
  }

  void protectUntil(double time)
  {
    readyTime_ = time;
  }

  void resumeTo(double request, double time)
  {
    filtered_ = target_ = candidate_ = normalizedMotionScale(request);
    lastTime_ = candidateSince_ = time;
    initialized_ = true;
  }

  double target() const
  {
    return target_;
  }

  double filtered() const
  {
    return filtered_;
  }

  double delay(double time) const
  {
    if(std::abs(candidate_ - target_) < 1e-9)
    {
      return std::max(0.0, readyTime_ - time);
    }
    return std::max(0.0, std::max(readyTime_, candidateSince_ + 0.5) - time);
  }

private:
  double filtered_ = 1.0;
  double target_ = 1.0;
  double candidate_ = 1.0;
  double lastTime_ = 0.0;
  double candidateSince_ = 0.0;
  double readyTime_ = 0.0;
  bool initialized_ = false;
};
} // namespace LMC
