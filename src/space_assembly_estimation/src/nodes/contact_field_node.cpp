// Frozen K60 contact-field worker: PCF registration, RAC-only prior cache,
// shared-matrix CMR baseline and applied-target information services.
// No robot publishers or controller inputs.

#include <memory>
#include <stdexcept>
#include <string>

#include <json/json.h>
#include <ros/ros.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_estimation/contact_field_model.h"
#include "space_assembly_estimation/contact_field_worker.h"

namespace estimation = space_assembly_estimation;
namespace cf = space_assembly_estimation::contact_field;

namespace {

Json::Value jsonFromXmlRpc(XmlRpc::XmlRpcValue &value) {
  switch (value.getType()) {
  case XmlRpc::XmlRpcValue::TypeBoolean:
    return Json::Value(static_cast<bool>(value));
  case XmlRpc::XmlRpcValue::TypeInt:
    return Json::Value(static_cast<int>(value));
  case XmlRpc::XmlRpcValue::TypeDouble:
    return Json::Value(static_cast<double>(value));
  case XmlRpc::XmlRpcValue::TypeString:
    return Json::Value(static_cast<std::string>(value));
  case XmlRpc::XmlRpcValue::TypeArray: {
    Json::Value array(Json::arrayValue);
    for (int i = 0; i < value.size(); ++i) array.append(jsonFromXmlRpc(value[i]));
    return array;
  }
  case XmlRpc::XmlRpcValue::TypeStruct: {
    Json::Value object(Json::objectValue);
    for (auto &member : value) object[member.first] = jsonFromXmlRpc(member.second);
    return object;
  }
  default:
    throw std::runtime_error("unsupported ROS parameter type in shared probe configuration");
  }
}

Json::Value requiredParameter(const std::string &name) {
  XmlRpc::XmlRpcValue value;
  if (!ros::param::get(name, value)) throw std::runtime_error("missing ROS parameter " + name);
  return jsonFromXmlRpc(value);
}

std::string requiredString(const ros::NodeHandle &node, const std::string &name) {
  std::string value;
  if (!node.getParam(name, value) || value.empty()) throw std::runtime_error("~" + name + " is required");
  return value;
}

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "contact_field_k60_worker");
  ros::NodeHandle node;
  ros::NodeHandle private_node("~");
  try {
    const std::string model_root = requiredString(private_node, "model_root");
    if (model_root.front() != '/') throw std::runtime_error("~model_root must be an absolute directory");
    if (private_node.param<std::string>("model_id", "") != cf::kModelId) {
      throw std::runtime_error("explicit frozen model acknowledgement required");
    }
    cf::WorkerOptions options;
    options.base_frame = private_node.param<std::string>("base_frame_id", "");
    if (options.base_frame.empty() || options.base_frame.front() == '/') {
      throw std::runtime_error("~base_frame_id must be the configured robot base without a leading slash");
    }
    const std::string service_name =
        private_node.param<std::string>("service_name", "/space_assembly/registration/contact_field_k60");
    const std::string anchor_name = private_node.param<std::string>("anchor_service_name", service_name + "/anchor");
    if (service_name.front() != '/' || anchor_name.front() != '/' || anchor_name == service_name) {
      throw std::runtime_error("distinct absolute service names required");
    }

    const cf::ContactFieldModel model = cf::ContactFieldModel::load(model_root);
    std::string runtime_csv = private_node.param<std::string>("runtime_manifold_path", "");
    if (runtime_csv.empty()) {
      runtime_csv = requiredParameter("/space_assembly/config/experiment/online_contact_manifold/common/manifold_path")
                        .asString();
    }
    const double difference = cf::verifyRuntimeManifoldCsv(runtime_csv, model);

    options.request_timeout_s = private_node.param("request_timeout_s", 30.0);
    options.shared_mode = private_node.param<std::string>("shared_probe_mode", "");
    options.shared_variant = private_node.param<std::string>("experiment_variant", "");
    if (!options.shared_mode.empty()) {
      if (options.shared_mode != "collect" && options.shared_mode != "reuse") {
        throw std::runtime_error("invalid shared matrix probe mode");
      }
      options.shared_probe_path = requiredString(private_node, "shared_probe_path");
      options.shared_block_id = requiredString(private_node, "shared_block_id");
      options.bias_id = requiredString(private_node, "bias_id");
      Json::Value configuration(Json::objectValue);
      for (const char *name : {"experiment", "control", "robot"}) {
        configuration[name] = requiredParameter(std::string("/space_assembly/config/") + name);
      }
      for (const char *name : {"type", "algorithm", "joint_hold_only"}) {
        configuration["controller_identity"][name] = requiredParameter(std::string("/space_assembly_controller/") + name);
      }
      options.configuration = configuration;
    }
    cf::ContactFieldWorker worker(model, options);

    ROS_INFO("contact_field_k60 model preflight: %zu exact model positions; max difference=%g", model.size(),
             difference);
    ros::ServiceServer service = node.advertiseService<estimation::RegisterContactField::Request,
                                                       estimation::RegisterContactField::Response>(
        service_name, [&worker](estimation::RegisterContactField::Request &request,
                                estimation::RegisterContactField::Response &response) {
          response = worker.handle(request);
          return true;
        });
    ros::ServiceServer anchor = node.advertiseService<estimation::EvaluateCaptureAnchor::Request,
                                                      estimation::EvaluateCaptureAnchor::Response>(
        anchor_name, [&worker](estimation::EvaluateCaptureAnchor::Request &request,
                               estimation::EvaluateCaptureAnchor::Response &response) {
          response = worker.handleAnchor(request);
          return true;
        });
    ROS_INFO("contact_field_k60 ready: model=%s; registration and applied-target information only", cf::kModelId);
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("contact_field_k60 worker failed to start: " << error.what());
    return 1;
  }
  return 0;
}
