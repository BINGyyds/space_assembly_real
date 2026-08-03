#include "space_assembly_runtime/contact_manifold.h"

#include <cmath>
#include <initializer_list>
#include <sstream>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <xmlrpcpp/XmlRpcValue.h>

namespace space_assembly_runtime {
namespace contact_manifold {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;

constexpr double kRotationTolerance = 1.0e-6;
constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool hasOnlyKeys(const XmlValue &value,
                 std::initializer_list<const char *> allowed,
                 const std::string &path, std::string *detail) {
  if (value.getType() != XmlValue::TypeStruct) {
    return fail(detail, path + ": expected map");
  }
  for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
    bool recognized = false;
    for (const char *key : allowed) {
      if (iterator->first == key) {
        recognized = true;
        break;
      }
    }
    if (!recognized) {
      return fail(detail, path + "." + iterator->first + ": unknown key");
    }
  }
  return true;
}

bool requireMember(const XmlValue &value, const char *key,
                   const std::string &path, std::string *detail) {
  if (!value.hasMember(key)) {
    return fail(detail, path + "." + key + ": missing required key");
  }
  return true;
}

bool parseString(const XmlValue &value, const std::string &path,
                 std::string *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeString) {
    return fail(detail, path + ": expected non-empty string");
  }
  const std::string candidate = static_cast<std::string>(value);
  if (candidate.empty() || candidate.front() == '/') {
    return fail(detail,
                path +
                    ": TF frame must be non-empty and must not start with '/'");
  }
  *output = candidate;
  return true;
}

bool parseNumber(const XmlValue &value, const std::string &path, double *output,
                 std::string *detail) {
  double candidate = 0.0;
  if (value.getType() == XmlValue::TypeInt) {
    candidate = static_cast<int>(value);
  } else if (value.getType() == XmlValue::TypeDouble) {
    candidate = static_cast<double>(value);
  } else {
    return fail(detail, path + ": expected finite number");
  }
  if (!std::isfinite(candidate)) {
    return fail(detail, path + ": expected finite number");
  }
  *output = candidate;
  return true;
}

bool parsePositiveInteger(const XmlValue &value, const std::string &path,
                          std::uint64_t *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeInt) {
    return fail(detail, path + ": expected positive integer");
  }
  const int candidate = static_cast<int>(value);
  if (candidate <= 0) {
    return fail(detail, path + ": expected positive integer");
  }
  *output = static_cast<std::uint64_t>(candidate);
  return true;
}

bool parseNumberArray(const XmlValue &value, int expected_size,
                      const std::string &path, std::vector<double> *output,
                      std::string *detail) {
  if (value.getType() != XmlValue::TypeArray || value.size() != expected_size) {
    std::ostringstream message;
    message << path << ": expected numeric array length " << expected_size;
    return fail(detail, message.str());
  }
  std::vector<double> candidate(static_cast<std::size_t>(expected_size));
  for (int index = 0; index < expected_size; ++index) {
    std::ostringstream element_path;
    element_path << path << '[' << index << ']';
    if (!parseNumber(value[index], element_path.str(),
                     &candidate[static_cast<std::size_t>(index)], detail)) {
      return false;
    }
  }
  *output = std::move(candidate);
  return true;
}

bool parseRotation(const XmlValue &value, const std::string &path,
                   Eigen::Matrix3d *output, std::string *detail) {
  std::vector<double> values;
  if (!parseNumberArray(value, 9, path, &values, detail)) {
    return false;
  }
  Eigen::Matrix3d rotation;
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      rotation(row, column) =
          values[static_cast<std::size_t>(row * 3 + column)];
    }
  }
  const double orthogonality_error =
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm();
  const double determinant_error = std::abs(rotation.determinant() - 1.0);
  if (!std::isfinite(orthogonality_error) ||
      orthogonality_error >= kRotationTolerance ||
      !std::isfinite(determinant_error) ||
      determinant_error >= kRotationTolerance) {
    return fail(detail, path + ": expected a proper SO(3) rotation matrix");
  }
  *output = rotation;
  return true;
}

bool parseVector3(const XmlValue &value, const std::string &path,
                  Eigen::Vector3d *output, std::string *detail) {
  std::vector<double> values;
  if (!parseNumberArray(value, 3, path, &values, detail)) {
    return false;
  }
  *output = Eigen::Vector3d(values[0], values[1], values[2]);
  return true;
}

bool readRoot(const ros::NodeHandle &node_handle, XmlValue *value,
              std::string *detail) {
  if (!node_handle.getParam("", *value)) {
    return fail(detail,
                node_handle.getNamespace() + ": configuration is missing");
  }
  return true;
}

Eigen::Matrix4d
transformFromPositionRpyDegrees(const Eigen::Vector3d &position,
                                const Eigen::Vector3d &rpy_degrees) {
  const Eigen::Vector3d rpy = rpy_degrees * kDegreesToRadians;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) =
      (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  transform.block<3, 1>(0, 3) = position;
  return transform;
}

} // namespace

bool loadDockingInterfaceConfig(const ros::NodeHandle &robot_config_root,
                                const std::string &expected_attachment_frame,
                                DockingInterfaceConfig *config,
                                std::string *detail) {
  if (config == nullptr) {
    return fail(detail, "docking_interface output pointer is null");
  }
  const ros::NodeHandle node(robot_config_root, "docking_interface");
  const std::string path = "robot_profile.docking_interface";
  XmlValue value;
  if (!readRoot(node, &value, detail) ||
      !hasOnlyKeys(value,
                   {"attachment_frame_id", "male_frame_id",
                    "rotation_attachment_male", "position_attachment_male"},
                   path, detail)) {
    return false;
  }
  for (const char *key :
       {"attachment_frame_id", "male_frame_id", "rotation_attachment_male",
        "position_attachment_male"}) {
    if (!requireMember(value, key, path, detail)) {
      return false;
    }
  }

  DockingInterfaceConfig candidate;
  if (!parseString(value["attachment_frame_id"], path + ".attachment_frame_id",
                   &candidate.attachment_frame_id, detail) ||
      !parseString(value["male_frame_id"], path + ".male_frame_id",
                   &candidate.male_frame_id, detail)) {
    return false;
  }
  if (candidate.attachment_frame_id != expected_attachment_frame) {
    return fail(detail, path + ".attachment_frame_id must match tcp_frame_id " +
                            expected_attachment_frame);
  }
  if (candidate.male_frame_id == candidate.attachment_frame_id) {
    return fail(detail, path + ": attachment and male frames must be distinct");
  }

  Eigen::Matrix3d rotation;
  if (!parseRotation(value["rotation_attachment_male"],
                     path + ".rotation_attachment_male", &rotation, detail)) {
    return false;
  }
  candidate.transform_attachment_male.block<3, 3>(0, 0) = rotation;

  const XmlValue &position = value["position_attachment_male"];
  if (position.getType() != XmlValue::TypeArray) {
    return fail(
        detail,
        path +
            ".position_attachment_male: expected [] or numeric array length 3");
  }
  if (position.size() == 3) {
    Eigen::Vector3d translation;
    if (!parseVector3(position, path + ".position_attachment_male",
                      &translation, detail)) {
      return false;
    }
    candidate.transform_attachment_male.block<3, 1>(0, 3) = translation;
    candidate.translation_configured = true;
  } else if (position.size() != 0) {
    return fail(
        detail,
        path +
            ".position_attachment_male: expected [] or numeric array length 3");
  }

  *config = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadOfflineContactManifoldConfig(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_male_frame,
    OfflineContactManifoldConfig *config, std::string *detail) {
  if (config == nullptr) {
    return fail(detail, "offline_contact_manifold output pointer is null");
  }
  const ros::NodeHandle node(experiment_config_root,
                             "offline_contact_manifold");
  const std::string path = "experiment.offline_contact_manifold";
  XmlValue value;
  if (!readRoot(node, &value, detail) ||
      !hasOnlyKeys(value,
                   {"female_frame_id", "male_frame_id", "min_sample_force_norm",
                    "max_sample_force_norm", "max_contact_samples"},
                   path, detail)) {
    return false;
  }
  for (const char *key :
       {"female_frame_id", "male_frame_id", "min_sample_force_norm",
        "max_sample_force_norm", "max_contact_samples"}) {
    if (!requireMember(value, key, path, detail)) {
      return false;
    }
  }

  OfflineContactManifoldConfig candidate;
  if (!parseString(value["female_frame_id"], path + ".female_frame_id",
                   &candidate.female_frame_id, detail) ||
      !parseString(value["male_frame_id"], path + ".male_frame_id",
                   &candidate.male_frame_id, detail) ||
      !parseNumber(value["min_sample_force_norm"],
                   path + ".min_sample_force_norm",
                   &candidate.min_sample_force_norm, detail) ||
      !parseNumber(value["max_sample_force_norm"],
                   path + ".max_sample_force_norm",
                   &candidate.max_sample_force_norm, detail) ||
      !parsePositiveInteger(value["max_contact_samples"],
                            path + ".max_contact_samples",
                            &candidate.max_contact_samples, detail)) {
    return false;
  }
  if (candidate.min_sample_force_norm <= 0.0 ||
      candidate.max_sample_force_norm < candidate.min_sample_force_norm) {
    return fail(detail, path + " force range is invalid");
  }
  if (candidate.male_frame_id != expected_male_frame) {
    return fail(detail, path + ".male_frame_id must match docking_interface " +
                            expected_male_frame);
  }
  if (candidate.female_frame_id == candidate.male_frame_id) {
    return fail(detail, path + ": female and male frames must be distinct");
  }

  *config = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadAlignedAttachmentPose(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_base_frame,
    const std::string &expected_attachment_frame,
    Eigen::Matrix4d *transform_base_aligned_attachment, std::string *detail) {
  if (transform_base_aligned_attachment == nullptr) {
    return fail(detail, "aligned_attachment_pose output pointer is null");
  }
  const ros::NodeHandle node(experiment_config_root,
                             "benchmark/aligned_attachment_pose");
  const std::string path = "experiment.benchmark.aligned_attachment_pose";
  XmlValue value;
  if (!readRoot(node, &value, detail) ||
      !hasOnlyKeys(value,
                   {"approved", "frame_id", "tcp_frame_id", "position",
                    "orientation_rotation_vector"},
                   path, detail)) {
    return false;
  }
  for (const char *key : {"approved", "frame_id", "tcp_frame_id", "position",
                          "orientation_rotation_vector"}) {
    if (!requireMember(value, key, path, detail)) {
      return false;
    }
  }
  if (value["approved"].getType() != XmlValue::TypeBoolean ||
      !static_cast<bool>(value["approved"])) {
    return fail(detail, path + ".approved must be true");
  }

  std::string base_frame;
  std::string attachment_frame;
  Eigen::Vector3d position;
  Eigen::Vector3d rotation_vector;
  if (!parseString(value["frame_id"], path + ".frame_id", &base_frame,
                   detail) ||
      !parseString(value["tcp_frame_id"], path + ".tcp_frame_id",
                   &attachment_frame, detail) ||
      !parseVector3(value["position"], path + ".position", &position, detail) ||
      !parseVector3(value["orientation_rotation_vector"],
                    path + ".orientation_rotation_vector", &rotation_vector,
                    detail)) {
    return false;
  }
  if (base_frame != expected_base_frame) {
    return fail(detail, path + ".frame_id must match base_frame_id " +
                            expected_base_frame);
  }
  if (attachment_frame != expected_attachment_frame) {
    return fail(detail, path + ".tcp_frame_id must match tcp_frame_id " +
                            expected_attachment_frame);
  }

  Eigen::Matrix4d candidate = Eigen::Matrix4d::Identity();
  candidate.block<3, 3>(0, 0) =
      space_assembly_common::lie_group::expRotation(rotation_vector);
  candidate.block<3, 1>(0, 3) = position;
  *transform_base_aligned_attachment = candidate;
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadBenchmarkBiasTransform(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_base_frame,
    const Eigen::Matrix4d &transform_base_aligned_attachment,
    const std::string &requested_bias_id, std::string *resolved_bias_id,
    Eigen::Matrix4d *transform_base_bias, std::string *detail) {
  if (resolved_bias_id == nullptr || transform_base_bias == nullptr) {
    return fail(detail, "benchmark bias output pointer is null");
  }

  const ros::NodeHandle benchmark_node(experiment_config_root, "benchmark");
  const ros::NodeHandle camera_node(benchmark_node, "virtual_camera");
  std::string camera_frame;
  double observation_height = 0.0;
  std::vector<double> camera_rpy_values;
  if (!camera_node.getParam("frame_id", camera_frame) ||
      !camera_node.getParam("observation_height", observation_height) ||
      !camera_node.getParam("orientation_rpy_deg", camera_rpy_values) ||
      camera_rpy_values.size() != 3U || camera_frame != expected_base_frame ||
      !std::isfinite(observation_height) || observation_height <= 0.0) {
    return fail(detail, "experiment.benchmark.virtual_camera is invalid");
  }
  const Eigen::Vector3d camera_rpy_degrees(
      camera_rpy_values[0], camera_rpy_values[1], camera_rpy_values[2]);
  if (!camera_rpy_degrees.allFinite()) {
    return fail(detail, "experiment.benchmark.virtual_camera is invalid");
  }

  std::string bias_id = requested_bias_id;
  if (bias_id.empty() && !benchmark_node.getParam("default_bias_id", bias_id)) {
    bias_id = "B00";
  }
  const ros::NodeHandle bias_node(benchmark_node, "bias_profiles/" + bias_id);
  std::vector<double> translation_values;
  std::vector<double> rpy_values;
  if (!bias_node.getParam("translation_camera", translation_values) ||
      !bias_node.getParam("rpy_camera_deg", rpy_values) ||
      translation_values.size() != 3U || rpy_values.size() != 3U) {
    return fail(detail, "unknown benchmark bias profile: " + bias_id);
  }
  const Eigen::Vector3d bias_translation(
      translation_values[0], translation_values[1], translation_values[2]);
  const Eigen::Vector3d bias_rpy_degrees(rpy_values[0], rpy_values[1],
                                         rpy_values[2]);
  if (!bias_translation.allFinite() || !bias_rpy_degrees.allFinite()) {
    return fail(detail, "benchmark bias profile must be finite");
  }

  Eigen::Vector3d camera_position =
      transform_base_aligned_attachment.block<3, 1>(0, 3);
  camera_position.z() += observation_height;
  const Eigen::Matrix4d transform_base_camera =
      transformFromPositionRpyDegrees(camera_position, camera_rpy_degrees);
  const Eigen::Matrix4d transform_camera_bias =
      transformFromPositionRpyDegrees(bias_translation, bias_rpy_degrees);
  *resolved_bias_id = bias_id;
  *transform_base_bias = transform_base_camera * transform_camera_bias *
                         transform_base_camera.inverse();
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

Eigen::Matrix4d deriveBaseFemaleTransform(
    const Eigen::Matrix4d &transform_base_aligned_attachment,
    const Eigen::Matrix4d &transform_attachment_male) {
  return transform_base_aligned_attachment * transform_attachment_male;
}

space_assembly_common::lie_group::Vector6d offlineMaleInFemaleCoordinates(
    const Eigen::Matrix4d &transform_base_attachment,
    const Eigen::Matrix4d &transform_base_female,
    const Eigen::Matrix4d &transform_attachment_male) {
  const Eigen::Matrix4d transform_female_male =
      transform_base_female.inverse() * transform_base_attachment *
      transform_attachment_male;
  return space_assembly_common::lie_group::logTransform(transform_female_male);
}

} // namespace contact_manifold
} // namespace space_assembly_runtime
