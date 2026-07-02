#pragma once

#include "space_assembly_control/impedance_algorithm.h"

namespace space_assembly_control {

/**
 * @brief SE(3) 李群阻抗算法。
 *
 * 算法层不依赖 ROS，使用 TCP body frame 下的动力学量计算关节力矩命令。
 */
class Se3ImpedanceAlgorithm
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    void reset();
    bool update(const ImpedanceInput& input, ImpedanceOutput& output);

private:
    struct State
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        math::Matrix6x7d previous_body_jacobian = math::Matrix6x7d::Zero();
        math::Matrix6x7d filtered_body_jacobian_dot = math::Matrix6x7d::Zero();
        bool has_previous_body_jacobian = false;
    };

    State state_;
};

}  // 命名空间 space_assembly_control
