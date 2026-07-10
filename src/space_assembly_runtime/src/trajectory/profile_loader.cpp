#include "space_assembly_runtime/trajectory/profile_loader.h"

#include <stdexcept>

#include <xmlrpcpp/XmlRpcValue.h>

namespace space_assembly_runtime {
namespace {

YAML::Node xmlRpcToYaml(const XmlRpc::XmlRpcValue &value) {
  switch (value.getType()) {
  case XmlRpc::XmlRpcValue::TypeBoolean:
    return YAML::Node(static_cast<bool>(value));
  case XmlRpc::XmlRpcValue::TypeInt:
    return YAML::Node(static_cast<int>(value));
  case XmlRpc::XmlRpcValue::TypeDouble:
    return YAML::Node(static_cast<double>(value));
  case XmlRpc::XmlRpcValue::TypeString:
    return YAML::Node(static_cast<std::string>(value));
  case XmlRpc::XmlRpcValue::TypeArray: {
    YAML::Node output(YAML::NodeType::Sequence);
    for (int index = 0; index < value.size(); ++index) {
      output.push_back(xmlRpcToYaml(value[index]));
    }
    return output;
  }
  case XmlRpc::XmlRpcValue::TypeStruct: {
    YAML::Node output(YAML::NodeType::Map);
    for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
      output[iterator->first] = xmlRpcToYaml(iterator->second);
    }
    return output;
  }
  default:
    return YAML::Node();
  }
}

} // namespace

YAML::Node readYamlParameter(const ros::NodeHandle &node_handle,
                             const std::string &name) {
  XmlRpc::XmlRpcValue value;
  if (!node_handle.getParam(name, value)) {
    return YAML::Node();
  }
  return xmlRpcToYaml(value);
}

} // namespace space_assembly_runtime
