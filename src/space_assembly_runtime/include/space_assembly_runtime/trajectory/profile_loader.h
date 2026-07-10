#pragma once

#include <string>

#include <ros/node_handle.h>
#include <yaml-cpp/yaml.h>

namespace space_assembly_runtime {

YAML::Node readYamlParameter(const ros::NodeHandle &node_handle,
                             const std::string &name);

} // namespace space_assembly_runtime
