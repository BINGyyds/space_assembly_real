#include "space_assembly_runtime/contact_manifold.h"

#include <cmath>
#include <initializer_list>
#include <sstream>
#include <utility>
#include <vector>

#include <xmlrpcpp/XmlRpcValue.h>

namespace space_assembly_runtime {
namespace contact_manifold {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;

constexpr double kRotationTolerance = 1.0e-6;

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
                   {"parent_frame_id", "peg_frame_id",
                    "rotation_attachment_peg", "position_attachment_peg"},
                   path, detail)) {
    return false;
  }
  for (const char *key :
       {"parent_frame_id", "peg_frame_id", "rotation_attachment_peg",
        "position_attachment_peg"}) {
    if (!requireMember(value, key, path, detail)) {
      return false;
    }
  }

  DockingInterfaceConfig candidate;
  if (!parseString(value["parent_frame_id"], path + ".parent_frame_id",
                   &candidate.attachment_frame_id, detail) ||
      !parseString(value["peg_frame_id"], path + ".peg_frame_id",
                   &candidate.peg_frame_id, detail)) {
    return false;
  }
  if (candidate.attachment_frame_id != expected_attachment_frame) {
    return fail(detail, path + ".parent_frame_id must match tcp_frame_id " +
                            expected_attachment_frame);
  }
  if (candidate.peg_frame_id == candidate.attachment_frame_id) {
    return fail(detail, path + ": attachment and peg frames must be distinct");
  }

  Eigen::Matrix3d rotation;
  if (!parseRotation(value["rotation_attachment_peg"],
                     path + ".rotation_attachment_peg", &rotation, detail)) {
    return false;
  }
  candidate.transform_attachment_peg.block<3, 3>(0, 0) = rotation;

  const XmlValue &position = value["position_attachment_peg"];
  if (position.getType() != XmlValue::TypeArray) {
    return fail(
        detail,
        path +
            ".position_attachment_peg: expected [] or numeric array length 3");
  }
  if (position.size() == 3) {
    Eigen::Vector3d translation;
    if (!parseVector3(position, path + ".position_attachment_peg", &translation,
                      detail)) {
      return false;
    }
    candidate.transform_attachment_peg.block<3, 1>(0, 3) = translation;
    candidate.translation_configured = true;
  } else if (position.size() != 0) {
    return fail(
        detail,
        path +
            ".position_attachment_peg: expected [] or numeric array length 3");
  }

  *config = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadOfflineContactManifoldConfig(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_peg_frame, OfflineContactManifoldConfig *config,
    std::string *detail) {
  if (config == nullptr) {
    return fail(detail, "offline_contact_manifold output pointer is null");
  }
  const ros::NodeHandle node(experiment_config_root,
                             "offline_contact_manifold");
  const std::string path = "experiment.offline_contact_manifold";
  XmlValue value;
  if (!readRoot(node, &value, detail) ||
      !hasOnlyKeys(value, {"hole_frame_id", "peg_frame_id", "aligned_h_T_p"},
                   path, detail)) {
    return false;
  }
  for (const char *key : {"hole_frame_id", "peg_frame_id", "aligned_h_T_p"}) {
    if (!requireMember(value, key, path, detail)) {
      return false;
    }
  }

  OfflineContactManifoldConfig candidate;
  if (!parseString(value["hole_frame_id"], path + ".hole_frame_id",
                   &candidate.hole_frame_id, detail) ||
      !parseString(value["peg_frame_id"], path + ".peg_frame_id",
                   &candidate.peg_frame_id, detail)) {
    return false;
  }
  if (candidate.peg_frame_id != expected_peg_frame) {
    return fail(detail, path + ".peg_frame_id must match docking_interface " +
                            expected_peg_frame);
  }
  if (candidate.hole_frame_id == candidate.peg_frame_id) {
    return fail(detail, path + ": hole and peg frames must be distinct");
  }

  const XmlValue &aligned = value["aligned_h_T_p"];
  const std::string aligned_path = path + ".aligned_h_T_p";
  if (!hasOnlyKeys(aligned, {"rotation", "position"}, aligned_path, detail) ||
      !requireMember(aligned, "rotation", aligned_path, detail) ||
      !requireMember(aligned, "position", aligned_path, detail)) {
    return false;
  }
  Eigen::Matrix3d rotation;
  Eigen::Vector3d position;
  if (!parseRotation(aligned["rotation"], aligned_path + ".rotation", &rotation,
                     detail) ||
      !parseVector3(aligned["position"], aligned_path + ".position", &position,
                    detail)) {
    return false;
  }
  candidate.transform_hole_peg_aligned.block<3, 3>(0, 0) = rotation;
  candidate.transform_hole_peg_aligned.block<3, 1>(0, 3) = position;

  *config = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadApprovedAttachmentTarget(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_base_frame,
    const std::string &expected_attachment_frame,
    Eigen::Matrix4d *transform_base_attachment_target, std::string *detail) {
  if (transform_base_attachment_target == nullptr) {
    return fail(detail, "ground_truth_target output pointer is null");
  }
  const ros::NodeHandle node(experiment_config_root,
                             "benchmark/ground_truth_target");
  const std::string path = "experiment.benchmark.ground_truth_target";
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
  *transform_base_attachment_target = candidate;
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

Eigen::Matrix4d
deriveBaseHoleTransform(const Eigen::Matrix4d &transform_base_attachment_target,
                        const Eigen::Matrix4d &transform_attachment_peg,
                        const Eigen::Matrix4d &transform_hole_peg_aligned) {
  return transform_base_attachment_target * transform_attachment_peg *
         transform_hole_peg_aligned.inverse();
}

space_assembly_common::lie_group::Vector6d
offlineCoordinates(const Eigen::Matrix4d &transform_base_attachment,
                   const Eigen::Matrix4d &transform_base_hole,
                   const Eigen::Matrix4d &transform_attachment_peg) {
  const Eigen::Matrix4d transform_hole_peg = transform_base_hole.inverse() *
                                             transform_base_attachment *
                                             transform_attachment_peg;
  return space_assembly_common::lie_group::logTransform(transform_hole_peg);
}

} // namespace contact_manifold
} // namespace space_assembly_runtime
