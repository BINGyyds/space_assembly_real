#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <space_assembly_common/geometry.h>
#include <space_assembly_estimation/kd_tree.h>

namespace space_assembly_estimation {

using TransformVector = std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>;

namespace contact_field {

using Vector5d = Eigen::Matrix<double, 5, 1>;
using Vector6d = space_assembly_common::lie_group::Vector6d;
using FeatureMatrix = Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor>;

inline constexpr std::size_t kNeighbors = 60U;
// Chart axes predicting contact height (axis 2): x, y, rx, ry, rz.
inline constexpr std::array<int, 5> kPlaneAxes = {0, 1, 3, 4, 5};

// Blended contact height and its slope at one five-axis chart point.
struct FieldValue {
  double height = 0.0;
  Vector5d gradient = Vector5d::Zero();
  bool local_valid = false;    // the K60 plane had at least one eligible normal
  double radius = 0.0;         // largest K60 neighbour distance
  std::size_t eligible = 0U;   // eligible normals among the K60 neighbours
};

// Offline PCF model: contact manifold, K60 local planes and smooth field.
class ContactFieldModel {
public:
  // root contains model_manifest.json (model_id) and
  // models/{manifold,local_field,smooth_field}.npz and models/calibration.json.
  static ContactFieldModel load(const std::string &root);

  const std::string &modelId() const { return model_id_; }
  std::size_t size() const { return transforms_.size(); }
  std::size_t usableCount() const { return usable_count_; }
  double blendWeight() const { return blend_weight_; }
  const Vector6d &featureScale() const { return feature_scale_; }
  const Eigen::Matrix4d &transform(std::size_t index) const { return transforms_[index]; }

  // Normalized local SE(3) chart coordinates of socket_T_tool, [x y z rx ry rz].
  Vector6d feature(const Eigen::Matrix4d &socket_t_tool) const;
  // Row i: chart coordinates of observation i relative to base_T_socket.
  FeatureMatrix features(const Eigen::Matrix4d &base_t_socket,
                         const TransformVector &observations_base_tool) const;

  // Height and slope of the blended field at a five-axis chart point.
  FieldValue evaluate(const Vector5d &x) const;

  // Six-axis chart coordinates of the offline poses and their tree (CMR).
  const std::vector<double> &manifoldFeatures() const { return manifold_features_; }
  const KdTree<6> &manifoldTree() const { return manifold_tree_; }

private:
  struct LocalPlane {
    bool valid = false;
    double offset = 0.0;
    Vector5d slope = Vector5d::Zero();
    double radius = 0.0;
    std::size_t eligible = 0U;
  };

  LocalPlane localPlane(const Vector5d &x) const;
  void smoothField(const Vector5d &x, double *height, Vector5d *gradient) const;

  TransformVector transforms_;
  Vector6d feature_scale_ = Vector6d::Ones();
  std::vector<double> manifold_features_;  // N x 6
  KdTree<6> manifold_tree_;

  std::vector<double> local_x_;      // N x 5
  std::vector<double> local_height_;
  std::vector<double> gradient_;     // N x 5, zero where not usable
  std::vector<bool> usable_;
  std::vector<double> canonical_keys_;  // N x 13: normal(6), x(5), height, usable
  std::size_t usable_count_ = 0U;
  KdTree<5> local_tree_;

  std::vector<double> centers_;      // M x 5
  std::vector<double> coefficients_; // 6 + M
  double width_ = 1.0;
  std::string kernel_;
  double blend_weight_ = 0.0;
  double plane_alpha_ = 0.1;  // derivative weight of the local plane fit
  std::string model_id_;
};

} // namespace contact_field
} // namespace space_assembly_estimation
