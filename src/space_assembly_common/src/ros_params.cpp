#include "space_assembly_common/ros_params.h"

#include <ros/console.h>

#include "space_assembly_common/math_utils.h"

namespace space_assembly_common {
namespace ros_params {

bool readVectorParam(const ros::NodeHandle &node_handle, const std::string &name,
                     const std::vector<double> &default_value, std::vector<double> *value) {
    if (value == nullptr) {
        return false;
    }

    if (!node_handle.getParam(name, *value)) {
        *value = default_value;
        return true;
    }
    if (value->size() != default_value.size()) {
        ROS_ERROR_STREAM("参数 " << node_handle.getNamespace() << "/" << name << " 长度应为 " << default_value.size());
        return false;
    }
    return true;
}

bool readVector3Param(const ros::NodeHandle &node_handle, const std::string &name, const Eigen::Vector3d &default_value,
                      Eigen::Vector3d *value) {
    if (value == nullptr) {
        return false;
    }

    std::vector<double> values;
    if (!readVectorParam(node_handle, name, math_utils::vectorToStd(default_value), &values)) {
        return false;
    }
    *value = Eigen::Vector3d(values[0], values[1], values[2]);
    return true;
}

bool readMatrix3Param(const ros::NodeHandle &node_handle, const std::string &name, const Eigen::Matrix3d &default_value,
                      Eigen::Matrix3d *value) {
    if (value == nullptr) {
        return false;
    }

    std::vector<double> values;
    if (!readVectorParam(node_handle, name, math_utils::matrixToRowMajorStd(default_value), &values)) {
        return false;
    }
    *value << values[0], values[1], values[2], values[3], values[4], values[5], values[6], values[7], values[8];
    return true;
}

bool readVector6Param(const ros::NodeHandle &node_handle, const std::string &name,
                      const lie_group::Vector6d &default_value, lie_group::Vector6d *value) {
    if (value == nullptr) {
        return false;
    }

    std::vector<double> default_values;
    default_values.reserve(lie_group::kTaskDof);
    for (Eigen::Index index = 0; index < default_value.size(); ++index) {
        default_values.push_back(default_value[index]);
    }

    std::vector<double> values;
    if (!readVectorParam(node_handle, name, default_values, &values)) {
        return false;
    }
    for (std::size_t index = 0; index < values.size(); ++index) {
        (*value)[static_cast<Eigen::Index>(index)] = values[index];
    }
    return true;
}

} // namespace ros_params
} // namespace space_assembly_common
