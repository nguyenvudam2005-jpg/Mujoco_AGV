#include "agv_controller/encoder_timing.hpp"
#include <chrono>
#include <cmath>

int main()
{
  agv_controller::EncoderTiming timing;
  using namespace std::chrono_literals;
  const auto start = agv_controller::EncoderTiming::TimePoint{};
  timing.observe(start, 100);
  timing.observe(start + 10ms, 100);
  timing.observe(start + 30ms, 100);
  timing.observe(start + 230ms, 100);
  return !(timing.total() == 3 && timing.late() == 1 &&
    std::abs(timing.maximum() - 200.0) < 1e-6 && timing.percentile(0.95) == 200.0 &&
    std::abs(timing.mean() - (230.0 / 3.0)) < 1e-6);
}
