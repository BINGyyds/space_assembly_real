#pragma once

#include "space_assembly_control/impedance_algorithm.h"

namespace space_assembly_control {

/**
 * @brief 传统笛卡尔阻抗算法。
 *
 * 算法层不依赖 ROS，将笛卡尔位姿和速度误差映射为关节力矩，并叠加
 * 基于质量加权伪逆的零空间姿态项。
 */
class ClassicalImpedanceAlgorithm
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    void reset();
    bool update(const ImpedanceInput& input, ImpedanceOutput& output);
};

}  // 命名空间 space_assembly_control
