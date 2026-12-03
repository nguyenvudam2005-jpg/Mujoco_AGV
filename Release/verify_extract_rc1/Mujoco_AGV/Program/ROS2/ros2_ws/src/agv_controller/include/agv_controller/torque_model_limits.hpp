#ifndef AGV_CONTROLLER__TORQUE_MODEL_LIMITS_HPP_
#define AGV_CONTROLLER__TORQUE_MODEL_LIMITS_HPP_
#include "agv_controller/wheel_pid_manager.hpp"
#include <array>
#include <string>
namespace agv_controller
{
// Static MJCF verification only; does not verify the model loaded by a bridge.
std::array<TorqueLimits, 4> loadTorqueModelLimits(const std::string & path);
}
#endif
