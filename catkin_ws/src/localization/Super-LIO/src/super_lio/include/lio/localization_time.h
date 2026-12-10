#pragma once

#include <cmath>

namespace LI2Sup {

inline bool validLocalizationStamp(double stamp) {
  return std::isfinite(stamp) && stamp > 0.0 && stamp < 4294967296.0;
}

class LocalizationTimeSequence {
public:
  enum class Result { Accepted, Invalid, Duplicate, OutOfOrder, Reset };

  Result observe(double stamp) {
    if (!validLocalizationStamp(stamp)) return Result::Invalid;
    if (stamp >= latest_) {
      candidate_count_ = 0;
      if (stamp == latest_) return Result::Duplicate;
      latest_ = stamp;
      return Result::Accepted;
    }
    if (candidate_count_ && stamp == candidate_) return Result::Duplicate;
    candidate_count_ = candidate_count_ && stamp > candidate_ ? candidate_count_ + 1 : 1;
    candidate_ = stamp;
    // Three increasing samples below the high-water mark distinguish
    // a continued stream on the new timeline from one delayed packet.
    return candidate_count_ >= 3 ? Result::Reset : Result::OutOfOrder;
  }

  double latest() const { return latest_; }

private:
  double latest_ = 0.0;
  double candidate_ = 0.0;
  int candidate_count_ = 0;
};

}  // namespace LI2Sup
