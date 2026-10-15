#include "space_assembly_estimation/contact_field_model.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include <Eigen/LU>
#include <json/json.h>

#include "space_assembly_estimation/npz_reader.h"

namespace space_assembly_estimation {
namespace contact_field {
namespace {

namespace lie = space_assembly_common::lie_group;

Json::Value readJson(const std::string &path) {
  std::ifstream stream(path);
  Json::Value value;
  Json::Reader reader;
  if (!stream || !reader.parse(stream, value, false)) {
    throw std::runtime_error("contact field: cannot read " + path);
  }
  return value;
}

} // namespace

ContactFieldModel ContactFieldModel::load(const std::string &root) {
  ContactFieldModel model;
  model.model_id_ = readJson(root + "/model_manifest.json")["model_id"].asString();
  const std::string models = root + "/models/";

  // Offline contact manifold and its local SE(3) chart (identity reference).
  const npz::Archive manifold = npz::load(models + "manifold.npz");
  const std::size_t count = manifold.at("transforms").shape.empty() ? 0U : manifold.at("transforms").shape[0];
  const std::vector<double> transforms = npz::require(manifold, "transforms", {count, 4U, 4U}).doubles();
  const std::vector<double> reference = npz::require(manifold, "reference_pose", {6U}).doubles();
  const std::vector<double> scale = npz::require(manifold, "feature_scale", {6U}).doubles();
  if (std::any_of(reference.begin(), reference.end(), [](double v) { return v != 0.0; })) {
    throw std::runtime_error("contact field: the chart reference pose must be the identity");
  }
  for (std::size_t axis = 0; axis < 6U; ++axis) model.feature_scale_[static_cast<Eigen::Index>(axis)] = scale[axis];
  model.transforms_.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    model.transforms_[i] =
        Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(transforms.data() + 16U * i);
  }
  model.manifold_features_.resize(6U * count);
  for (std::size_t i = 0; i < count; ++i) {
    const Vector6d q = model.feature(model.transforms_[i]);
    std::copy(q.data(), q.data() + 6, model.manifold_features_.begin() + 6U * i);
  }
  model.manifold_tree_ = KdTree<6>(model.manifold_features_);

  // K60 local planes: positions, heights and wrench-derived normals.
  const npz::Archive local = npz::load(models + "local_field.npz");
  model.plane_alpha_ = local.at("alpha").scalarDouble();
  model.local_x_ = npz::require(local, "x", {count, 5U}).doubles();
  model.local_height_ = npz::require(local, "height", {count}).doubles();
  std::vector<double> normal = npz::require(local, "normal", {count, 6U}).doubles();
  model.usable_ = npz::require(local, "usable", {count}).booleans();
  model.gradient_.assign(5U * count, 0.0);
  model.canonical_keys_.resize(13U * count);
  for (std::size_t i = 0; i < count; ++i) {
    double *n = normal.data() + 6U * i;
    if (n[2] < 0.0) {
      for (int axis = 0; axis < 6; ++axis) n[axis] = -n[axis];
    }
    if (model.usable_[i]) {
      ++model.usable_count_;
      for (std::size_t j = 0; j < 5U; ++j) model.gradient_[5U * i + j] = -n[kPlaneAxes[j]] / n[2];
    }
    // Canonical neighbour order keys, as NumPy lexsort over nan_to_num(normal), x, height, usable.
    double *key = model.canonical_keys_.data() + 13U * i;
    for (int axis = 0; axis < 6; ++axis) key[axis] = std::isnan(n[axis]) ? 0.0 : n[axis];
    for (std::size_t j = 0; j < 5U; ++j) key[6 + j] = model.local_x_[5U * i + j];
    key[11] = model.local_height_[i];
    key[12] = model.usable_[i] ? 1.0 : 0.0;
  }
  model.local_tree_ = KdTree<5>(model.local_x_);

  // Smooth global height field H (radial basis on five chart axes).
  const npz::Archive smooth = npz::load(models + "smooth_field.npz");
  const std::size_t centers = smooth.at("centers").shape.empty() ? 0U : smooth.at("centers").shape[0];
  model.centers_ = npz::require(smooth, "centers", {centers, 5U}).doubles();
  model.coefficients_ = npz::require(smooth, "coef", {centers + 6U}).doubles();
  model.width_ = smooth.at("width").scalarDouble();
  model.kernel_ = smooth.at("kernel").text();

  model.blend_weight_ = readJson(models + "calibration.json")["lambda_value"].asDouble();
  return model;
}

Vector6d ContactFieldModel::feature(const Eigen::Matrix4d &socket_t_tool) const {
  // The chart reference is the identity, so its inverse is not applied.
  return lie::logTransform(socket_t_tool).cwiseQuotient(feature_scale_);
}

FeatureMatrix ContactFieldModel::features(const Eigen::Matrix4d &base_t_socket,
                                          const TransformVector &observations_base_tool) const {
  Eigen::Matrix4d socket_t_base = Eigen::Matrix4d::Identity();
  socket_t_base.block<3, 3>(0, 0) = base_t_socket.block<3, 3>(0, 0).transpose();
  socket_t_base.block<3, 1>(0, 3) =
      -base_t_socket.block<3, 3>(0, 0).transpose() * base_t_socket.block<3, 1>(0, 3);
  FeatureMatrix result(static_cast<Eigen::Index>(observations_base_tool.size()), 6);
  for (std::size_t i = 0; i < observations_base_tool.size(); ++i) {
    result.row(static_cast<Eigen::Index>(i)) = feature(socket_t_base * observations_base_tool[i]).transpose();
  }
  return result;
}

ContactFieldModel::LocalPlane ContactFieldModel::localPlane(const Vector5d &x) const {
  std::vector<KdTree<5>::Neighbor> neighbors;
  local_tree_.nearest(x.data(), kNeighbors, &neighbors);
  LocalPlane plane;
  plane.radius = std::sqrt(neighbors.back().squared_distance);
  // Fit in canonical order so the result does not depend on the search order.
  std::stable_sort(neighbors.begin(), neighbors.end(),
                   [this](const KdTree<5>::Neighbor &a, const KdTree<5>::Neighbor &b) {
                     const double *ka = canonical_keys_.data() + 13U * a.index;
                     const double *kb = canonical_keys_.data() + 13U * b.index;
                     return std::lexicographical_compare(ka, ka + 13, kb, kb + 13);
                   });
  Eigen::Matrix<double, 6, 6> normal_matrix = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, 6, 1> right_side = Eigen::Matrix<double, 6, 1>::Zero();
  Vector5d gradient_sum = Vector5d::Zero();
  for (const auto &neighbor : neighbors) {
    const std::size_t i = neighbor.index;
    Eigen::Matrix<double, 6, 1> row;
    row[0] = 1.0;
    for (int j = 0; j < 5; ++j) row[j + 1] = local_x_[5U * i + static_cast<std::size_t>(j)] - x[j];
    normal_matrix.noalias() += row * row.transpose();
    right_side.noalias() += row * local_height_[i];
    if (usable_[i]) {
      ++plane.eligible;
      gradient_sum += Eigen::Map<const Vector5d>(gradient_.data() + 5U * i);
    }
  }
  if (plane.eligible == 0U) return plane;
  // Derivative-regularized local plane: sum_i (h_i - plane)^2 + beta sum_j |slope - g_j|^2.
  const double eligible = static_cast<double>(plane.eligible);
  const double beta = plane_alpha_ * static_cast<double>(neighbors.size()) / eligible;
  normal_matrix.bottomRightCorner<5, 5>().diagonal().array() += beta * eligible;
  right_side.tail<5>() += beta * gradient_sum;
  const Eigen::Matrix<double, 6, 1> coefficients = normal_matrix.partialPivLu().solve(right_side);
  plane.valid = true;
  plane.offset = coefficients[0];
  plane.slope = coefficients.tail<5>();
  return plane;
}

void ContactFieldModel::smoothField(const Vector5d &x, double *height, Vector5d *gradient) const {
  const std::size_t count = centers_.size() / 5U;
  const double width_sq = width_ * width_;
  double value = coefficients_[0];
  for (int j = 0; j < 5; ++j) value += x[j] * coefficients_[static_cast<std::size_t>(j) + 1U];
  double weighted_sum = 0.0;
  Vector5d weighted_centers = Vector5d::Zero();
  for (std::size_t c = 0; c < count; ++c) {
    const Eigen::Map<const Vector5d> center(centers_.data() + 5U * c);
    const double squared = (x - center).squaredNorm();
    const double t = squared / width_sq;
    double k = 0.0;
    double factor = 0.0;
    if (kernel_ == "gaussian") {
      k = std::exp(-0.5 * t);
      factor = -k / width_sq;
    } else if (kernel_ == "laplace") {
      k = std::exp(-std::sqrt(std::max(t, 0.0)));
      factor = -k / (width_ * std::max(std::sqrt(squared), 1e-15));
    } else if (kernel_ == "imq") {
      k = 1.0 / std::sqrt(1.0 + t);
      factor = -k * k * k / width_sq;
    } else {
      const double log_t = std::log(std::max(t, 1e-30));
      k = 0.5 * t * log_t;
      factor = (log_t + 1.0) / width_sq;
    }
    const double coefficient = coefficients_[6U + c];
    value += k * coefficient;
    weighted_sum += factor * coefficient;
    weighted_centers += factor * coefficient * center;
  }
  *height = value;
  *gradient = Eigen::Map<const Vector5d>(coefficients_.data() + 1) + weighted_sum * x - weighted_centers;
}

FieldValue ContactFieldModel::evaluate(const Vector5d &x) const {
  const LocalPlane plane = localPlane(x);
  double smooth_height = 0.0;
  Vector5d smooth_gradient;
  smoothField(x, &smooth_height, &smooth_gradient);
  FieldValue value;
  value.local_valid = plane.valid;
  value.radius = plane.radius;
  value.eligible = plane.eligible;
  // Without an eligible local normal the field falls back to H alone.
  const double weight = plane.valid ? blend_weight_ : 0.0;
  const double local_height = plane.valid ? plane.offset : smooth_height;
  const Vector5d local_gradient = plane.valid ? plane.slope : smooth_gradient;
  value.height = (1.0 - weight) * smooth_height + weight * local_height;
  value.gradient = (1.0 - weight) * smooth_gradient + weight * local_gradient;
  return value;
}

} // namespace contact_field
} // namespace space_assembly_estimation
