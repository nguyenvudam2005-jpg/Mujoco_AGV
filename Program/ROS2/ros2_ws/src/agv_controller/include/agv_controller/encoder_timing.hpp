#ifndef AGV_CONTROLLER__ENCODER_TIMING_HPP_
#define AGV_CONTROLLER__ENCODER_TIMING_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace agv_controller
{
// Callback arrival intervals measured at the motor subscriber, never sensor timestamps.
class EncoderTiming
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  void observe(TimePoint now, double late_limit_ms)
  {
    if (have_previous_) {
      const double ms = std::chrono::duration<double, std::milli>(now - previous_).count();
      if (ms >= 0.0) {
        values_[next_] = ms; next_ = (next_ + 1) % values_.size();
        count_ = std::min(count_ + 1, values_.size()); ++total_;
        max_ms_ = std::max(max_ms_, ms); if (ms >= late_limit_ms) {++late_;}
      }
    }
    previous_ = now; have_previous_ = true;
  }
  double mean() const
  {
    if (!count_) {return -1.0;}
    double sum = 0; for (std::size_t i = 0; i < count_; ++i) {sum += values_[i];}
    return sum / count_;
  }
  double percentile(double fraction) const
  {
    if (!count_) {return -1.0;}
    auto sorted = values_; std::sort(sorted.begin(), sorted.begin() + count_);
    const auto rank = static_cast<std::size_t>(std::ceil(fraction * count_));
    return sorted[std::min(count_ - 1, rank ? rank - 1 : 0)];
  }
  double maximum() const {return total_ ? max_ms_ : -1.0;}
  std::uint64_t total() const {return total_;}
  std::uint64_t late() const {return late_;}
private:
  std::array<double, 512> values_{};
  std::size_t count_{0}, next_{0};
  std::uint64_t total_{0}, late_{0};
  TimePoint previous_{}; bool have_previous_{false}; double max_ms_{0.0};
};
}  // namespace agv_controller
#endif
