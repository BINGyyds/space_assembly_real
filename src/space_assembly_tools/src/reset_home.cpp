#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <string>
#include <vector>

#include <franka/exception.h>
#include <franka/robot.h>
#include <ros/ros.h>

constexpr std::size_t kJointCount = 7;
constexpr double kNominalMaxJointVelocity = 0.5;
constexpr double kMinimumMotionDuration = 5.0;

/**
 * @brief 实验结束后的 Franka Home reset 入口。
 *
 * 节点读取当前关节角和配置中的 Home 关节角，在关节空间生成五次多项式轨迹，
 * 再通过 libfranka joint-position callback 低速跟踪到 Home。
 *
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 执行成功返回 0，参数或 libfranka 执行失败返回非零。
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "reset_home");
    ros::NodeHandle private_nh("~");

    std::string robot_ip;
    double speed_factor = 0.10;
    std::vector<double> home_joint_values;
    std::array<double, kJointCount> home_joint_position{};

    private_nh.param<std::string>("robot_ip", robot_ip, "");
    ros::NodeHandle motion_nh(private_nh, "motion");
    motion_nh.param("speed_factor", speed_factor, speed_factor);
    motion_nh.getParam("home_joint_position", home_joint_values);

    if (robot_ip.empty()) {
        ROS_FATAL("reset_home: `robot_ip` is empty");
        return 1;
    }
    if (speed_factor <= 0.0 || speed_factor > 1.0) {
        ROS_FATAL_STREAM("reset_home: `speed_factor` must be in (0, 1], got " << speed_factor);
        return 1;
    }
    if (home_joint_values.size() != kJointCount) {
        ROS_FATAL_STREAM("reset_home: `home_joint_position` must contain " << kJointCount << " values");
        return 1;
    }
    std::copy(home_joint_values.begin(), home_joint_values.end(), home_joint_position.begin());

    try {
        ROS_INFO_STREAM("reset_home: connecting to Franka at " << robot_ip);
        franka::Robot robot(robot_ip);

        bool initialized = false;
        double elapsed_time = 0.0;
        double motion_duration = kMinimumMotionDuration;
        std::array<double, kJointCount> start_joint_position{};

        robot.control([&](const franka::RobotState& robot_state, franka::Duration period) -> franka::JointPositions {
            if (!initialized) {
                // 位置控制回调使用 q_d 作为起点，避免首周期位置命令跳变。
                start_joint_position = robot_state.q_d;

                double max_delta = 0.0;
                for (std::size_t i = 0; i < kJointCount; ++i) {
                    max_delta = std::max(max_delta, std::abs(home_joint_position[i] - start_joint_position[i]));
                }

                const double max_velocity = std::max(1.0e-3, kNominalMaxJointVelocity * speed_factor);
                motion_duration = std::max(kMinimumMotionDuration, max_delta / max_velocity);
                initialized = true;

                ROS_INFO_STREAM("reset_home: moving to home, max joint delta = " << max_delta
                                                                                << " rad, duration = "
                                                                                << motion_duration << " s");
            }

            elapsed_time += period.toSec();
            const double phase = std::clamp(elapsed_time / motion_duration, 0.0, 1.0);
            const double ratio = 10.0 * std::pow(phase, 3) - 15.0 * std::pow(phase, 4) + 6.0 * std::pow(phase, 5);

            std::array<double, kJointCount> command{};
            for (std::size_t i = 0; i < kJointCount; ++i) {
                command[i] = start_joint_position[i] + ratio * (home_joint_position[i] - start_joint_position[i]);
            }

            if (phase >= 1.0) {
                ROS_INFO("reset_home: reached home joint position");
                return franka::MotionFinished(franka::JointPositions(home_joint_position));
            }
            return franka::JointPositions(command);
        });
    } catch (const franka::Exception& exception) {
        ROS_FATAL_STREAM("reset_home: libfranka exception: " << exception.what());
        return 1;
    } catch (const std::exception& exception) {
        ROS_FATAL_STREAM("reset_home: exception: " << exception.what());
        return 1;
    }

    return 0;
}
