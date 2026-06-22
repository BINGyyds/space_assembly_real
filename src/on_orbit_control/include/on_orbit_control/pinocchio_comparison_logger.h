#pragma once

#include <memory>
#include <string>

namespace franka {
struct RobotState;
}

namespace ros {
class NodeHandle;
class Time;
}

namespace on_orbit_control {
namespace control {
struct FrankaModelData;
}  // namespace control

class PinocchioComparisonLogger
{
public:
    PinocchioComparisonLogger();
    ~PinocchioComparisonLogger();

    void configure(ros::NodeHandle& node_handle, const std::string& controller_name, const std::string& arm_id);
    void start();
    void stop();
    void update(const ros::Time& time,
                const control::FrankaModelData& model_data,
                const franka::RobotState& robot_state);

    bool enabled() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace on_orbit_control
