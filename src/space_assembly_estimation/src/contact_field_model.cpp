#include "space_assembly_estimation/contact_field_model.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <sstream>
#include <stdexcept>

#include <Eigen/LU>
#include <json/json.h>
#include <openssl/sha.h>

#include "space_assembly_estimation/contact_field_registration.h"
#include "space_assembly_estimation/npz_reader.h"

namespace space_assembly_estimation {
namespace contact_field {
namespace {

namespace lie = space_assembly_common::lie_group;

constexpr std::size_t kOfflinePositions = 19843U;
constexpr std::size_t kValidDerivatives = 10577U;
constexpr double kFrozenBlendWeight = 0.2379657218707821;
constexpr double kAlpha = 0.1;
constexpr double kChartTolerance = 1e-12;
constexpr const char *kLocalSource = "20260909 exact source-paired offline; wrench";

std::string readFile(const std::string &path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) throw std::runtime_error("contact field: cannot read " + path);
  return std::string((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
}

Json::Value parseJson(const std::string &text, const std::string &label) {
  Json::Value value;
  Json::Reader reader;
  if (!reader.parse(text, value, false)) {
    throw std::runtime_error("contact field: invalid JSON in " + label);
  }
  return value;
}

void requireFlag(bool condition, const std::string &message) {
  if (!condition) throw std::runtime_error("contact field: " + message);
}

} // namespace

std::string sha256Hex(const std::string &bytes) {
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(bytes.data()), bytes.size(), digest);
  std::ostringstream hex;
  for (const unsigned char value : digest) {
    hex << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(value);
  }
  return hex.str();
}

ContactFieldModel ContactFieldModel::load(const std::string &root) {
  ContactFieldModel model;
  model.manifest_text_ = readFile(root + "/model_manifest.json");
  const Json::Value manifest = parseJson(model.manifest_text_, "model_manifest.json");
  requireFlag(manifest["model_id"].asString() == kModelId, "frozen model manifest identity mismatch");
  const Json::Value &digests = manifest["artifact_digests"];
  requireFlag(digests.isObject() && digests.size() == 4U, "manifest must list the four model artifacts");
  for (const std::string &relative : digests.getMemberNames()) {
    requireFlag(relative.compare(0, 7, "models/") == 0 &&
                    relative.find('/', 7) == std::string::npos && relative.find("..") == std::string::npos,
                "invalid model artifact path " + relative);
    requireFlag(sha256Hex(readFile(root + "/" + relative)) == digests[relative].asString(),
                "frozen model content mismatch: " + relative);
  }
  const std::string models = root + "/models/";

  // Offline contact manifold and its local SE(3) chart.
  const npz::Archive manifold = npz::load(models + "manifold.npz");
  requireFlag(manifold.count("feature_space") && manifold.at("feature_space").text() == "local_se3",
              "manifold must use the local_se3 chart");
  const std::size_t count = manifold.at("transforms").shape.empty() ? 0U : manifold.at("transforms").shape[0];
  requireFlag(count == kOfflinePositions, "frozen model must hold 19843 offline positions");
  const std::vector<double> transforms = npz::require(manifold, "transforms", {count, 4U, 4U}).doubles();
  const std::vector<double> reference = npz::require(manifold, "reference_pose", {6U}).doubles();
  const std::vector<double> scale = npz::require(manifold, "feature_scale", {6U}).doubles();
  for (std::size_t axis = 0; axis < 6U; ++axis) {
    requireFlag(reference[axis] == 0.0, "chart reference pose must be the identity");
    requireFlag(std::isfinite(scale[axis]) && scale[axis] > 0.0, "invalid chart feature scale");
    model.feature_scale_[static_cast<Eigen::Index>(axis)] = scale[axis];
  }
  model.transforms_.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    model.transforms_[i] =
        Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(transforms.data() + 16U * i);
    requireSe3(model.transforms_[i], "offline manifold transform");
  }
  model.manifold_features_.resize(6U * count);
  for (std::size_t i = 0; i < count; ++i) {
    const Vector6d q = model.feature(model.transforms_[i]);
    requireFlag(q.allFinite(), "nonfinite offline chart coordinates");
    std::copy(q.data(), q.data() + 6, model.manifold_features_.begin() + 6U * i);
  }
  model.manifold_tree_ = KdTree<6>(model.manifold_features_);

  // K60 local planes: positions, heights and wrench-derived normals.
  const npz::Archive local = npz::load(models + "local_field.npz");
  requireFlag(local.at("algorithm_version").text() == "v2_canonical_farthest_pair" &&
                  local.at("max_iterations").scalarInteger() == 10 &&
                  local.at("max_halvings").scalarInteger() == 20 &&
                  local.at("alpha").scalarDouble() == kAlpha && local.at("seed").scalarInteger() == 404 &&
                  local.at("min_cluster").scalarInteger() == 10 &&
                  local.at("min_separation").scalarDouble() == 20.0,
              "local field algorithm constants differ from the frozen model");
  requireFlag(local.at("source").text() == kLocalSource, "local field source mismatch");
  requireFlag(npz::require(local, "feature_scale", {6U}).doubles() == scale &&
                  npz::require(local, "reference_pose", {6U}).doubles() == reference,
              "manifold/model coordinate chart mismatch");
  model.local_x_ = npz::require(local, "x", {count, 5U}).doubles();
  model.local_height_ = npz::require(local, "height", {count}).doubles();
  std::vector<double> normal = npz::require(local, "normal", {count, 6U}).doubles();
  model.usable_ = npz::require(local, "usable", {count}).booleans();
  model.gradient_.assign(5U * count, 0.0);
  model.canonical_keys_.resize(13U * count);
  for (std::size_t i = 0; i < count; ++i) {
    double *n = normal.data() + 6U * i;
    if (model.usable_[i]) {
      for (int axis = 0; axis < 6; ++axis) requireFlag(std::isfinite(n[axis]), "nonfinite usable normal");
      requireFlag(std::abs(n[2]) >= 0.1, "usable normal is nearly orthogonal to the height axis");
    }
    if (n[2] < 0.0) {
      for (int axis = 0; axis < 6; ++axis) n[axis] = -n[axis];
    }
    if (model.usable_[i]) {
      ++model.usable_count_;
      for (std::size_t j = 0; j < 5U; ++j) {
        model.gradient_[5U * i + j] = -n[kPlaneAxes[j]] / n[2];
        requireFlag(std::isfinite(model.gradient_[5U * i + j]), "nonfinite offline derivative");
      }
    }
    // Canonical neighbour order keys, as NumPy lexsort over nan_to_num(normal), x, height, usable.
    double *key = model.canonical_keys_.data() + 13U * i;
    for (int axis = 0; axis < 6; ++axis) key[axis] = std::isnan(n[axis]) ? 0.0 : n[axis];
    for (std::size_t j = 0; j < 5U; ++j) {
      const double x = model.local_x_[5U * i + j];
      requireFlag(std::isfinite(x), "nonfinite local field position");
      requireFlag(std::abs(model.manifold_features_[6U * i + kPlaneAxes[j]] - x) <= kChartTolerance,
                  "offline input/model position mismatch");
      key[6 + j] = x;
    }
    const double height = model.local_height_[i];
    requireFlag(std::isfinite(height) &&
                    std::abs(model.manifold_features_[6U * i + 2U] - height) <= kChartTolerance,
                "offline input/model height mismatch");
    key[11] = height;
    key[12] = model.usable_[i] ? 1.0 : 0.0;
  }
  requireFlag(model.usable_count_ == kValidDerivatives, "frozen model must hold 10577 valid derivatives");
  model.local_tree_ = KdTree<5>(model.local_x_);

  // Smooth global height field H (radial basis on five chart axes).
  const npz::Archive smooth = npz::load(models + "smooth_field.npz");
  const std::size_t centers = smooth.at("centers").shape.empty() ? 0U : smooth.at("centers").shape[0];
  model.centers_ = npz::require(smooth, "centers", {centers, 5U}).doubles();
  model.coefficients_ = npz::require(smooth, "coef", {centers + 6U}).doubles();
  model.width_ = smooth.at("width").scalarDouble();
  model.kernel_ = smooth.at("kernel").text();
  requireFlag(centers > 0U && std::isfinite(model.width_) && model.width_ > 0.0 &&
                  std::all_of(model.centers_.begin(), model.centers_.end(),
                              [](double v) { return std::isfinite(v); }) &&
                  std::all_of(model.coefficients_.begin(), model.coefficients_.end(),
                              [](double v) { return std::isfinite(v); }),
              "invalid smooth field");
  requireFlag(model.kernel_ == "gaussian" || model.kernel_ == "laplace" || model.kernel_ == "imq" ||
                  model.kernel_ == "thinplate",
              "unknown smooth field kernel " + model.kernel_);

  const Json::Value calibration = parseJson(readFile(models + "calibration.json"), "calibration.json");
  model.blend_weight_ = calibration["lambda_value"].asDouble();
  requireFlag(model.blend_weight_ == kFrozenBlendWeight, "frozen blend weight mismatch");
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
  const double beta = kAlpha * static_cast<double>(neighbors.size()) / eligible;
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
