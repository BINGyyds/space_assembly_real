#include "space_assembly_estimation/contact_manifold.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <limits>
#include <numeric>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace space_assembly_estimation {
namespace {

namespace lie = space_assembly_common::lie_group;

constexpr std::size_t kCsvColumns = 7U;
constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;
constexpr double kCsvCoordinateResolution = 1.0e-9;

using CoordinateKey = std::array<std::int64_t, lie::kTaskDof>;

struct CoordinateKeyHash {
  std::size_t operator()(const CoordinateKey &key) const noexcept {
    std::size_t seed = 0U;
    for (std::int64_t value : key) {
      seed ^= std::hash<std::int64_t>{}(value) + 0x9e3779b9U + (seed << 6U) +
              (seed >> 2U);
    }
    return seed;
  }
};

CoordinateKey coordinateKey(const lie::Vector6d &coordinates) {
  CoordinateKey key{};
  for (Eigen::Index axis = 0; axis < coordinates.size(); ++axis) {
    key[static_cast<std::size_t>(axis)] = static_cast<std::int64_t>(
        std::llround(coordinates[axis] / kCsvCoordinateResolution));
  }
  return key;
}

lie::Vector6d parseCoordinates(const std::string &line,
                               std::size_t line_number) {
  std::array<std::string, kCsvColumns> fields;
  std::stringstream stream(line);
  for (std::size_t index = 0; index < fields.size(); ++index) {
    if (!std::getline(stream, fields[index], ',')) {
      throw std::runtime_error("contact manifold CSV line " +
                               std::to_string(line_number) +
                               " must contain 7 columns");
    }
  }
  std::string extra;
  if (std::getline(stream, extra, ',')) {
    throw std::runtime_error("contact manifold CSV line " +
                             std::to_string(line_number) +
                             " must contain 7 columns");
  }

  lie::Vector6d coordinates;
  for (Eigen::Index axis = 0; axis < coordinates.size(); ++axis) {
    try {
      coordinates[axis] =
          std::stod(fields[static_cast<std::size_t>(axis) + 1U]);
    } catch (const std::exception &) {
      throw std::runtime_error("contact manifold CSV line " +
                               std::to_string(line_number) +
                               " contains a non-numeric coordinate");
    }
  }
  if (!coordinates.allFinite()) {
    throw std::runtime_error("contact manifold CSV line " +
                             std::to_string(line_number) +
                             " contains a non-finite coordinate");
  }
  return coordinates;
}

} // namespace

ContactManifold ContactManifold::loadCsv(const std::string &path) {
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("cannot open contact manifold CSV: " + path);
  }

  std::string line;
  if (!std::getline(input, line) ||
      line != "index,xi_x,xi_y,xi_z,xi_rx,xi_ry,xi_rz") {
    throw std::runtime_error("contact manifold CSV has an unexpected header: " +
                             path);
  }

  ContactManifold manifold;
  FeatureVector features;
  std::unordered_set<CoordinateKey, CoordinateKeyHash> unique_coordinates;
  std::size_t line_number = 1U;
  while (std::getline(input, line)) {
    ++line_number;
    if (line.empty()) {
      continue;
    }
    const Vector6d coordinates = parseCoordinates(line, line_number);
    ++manifold.source_sample_count_;
    if (!unique_coordinates.insert(coordinateKey(coordinates)).second) {
      continue;
    }
    features.push_back(coordinates);
    manifold.transforms_.push_back(lie::expTransform(coordinates));
  }
  if (features.empty()) {
    throw std::runtime_error("contact manifold CSV contains no samples: " +
                             path);
  }

  Vector6d mean = Vector6d::Zero();
  for (const Vector6d &feature : features) {
    mean += feature;
  }
  mean /= static_cast<double>(features.size());

  Vector6d variance = Vector6d::Zero();
  for (const Vector6d &feature : features) {
    variance += (feature - mean).cwiseAbs2();
  }
  variance /= static_cast<double>(features.size());
  manifold.feature_scale_ = variance.cwiseSqrt();
  const Vector6d minimum_scale =
      (Vector6d() << 1.0e-4, 1.0e-4, 1.0e-4, 0.1 * kDegreesToRadians,
       0.1 * kDegreesToRadians, 0.1 * kDegreesToRadians)
          .finished();
  manifold.feature_scale_ = manifold.feature_scale_.cwiseMax(minimum_scale);

  manifold.normalized_features_.reserve(features.size());
  for (const Vector6d &feature : features) {
    manifold.normalized_features_.push_back(
        feature.cwiseQuotient(manifold.feature_scale_));
  }

  std::vector<std::size_t> indices(features.size());
  std::iota(indices.begin(), indices.end(), 0U);
  manifold.tree_.reserve(features.size());
  manifold.root_ = manifold.buildTree(&indices, 0U, indices.size(), 0);
  return manifold;
}

int ContactManifold::buildTree(std::vector<std::size_t> *indices,
                               std::size_t begin, std::size_t end, int depth) {
  if (begin >= end) {
    return -1;
  }
  const int axis =
      depth % static_cast<int>(space_assembly_common::lie_group::kTaskDof);
  const std::size_t middle = begin + (end - begin) / 2U;
  std::nth_element(indices->begin() + static_cast<std::ptrdiff_t>(begin),
                   indices->begin() + static_cast<std::ptrdiff_t>(middle),
                   indices->begin() + static_cast<std::ptrdiff_t>(end),
                   [this, axis](std::size_t lhs, std::size_t rhs) {
                     return normalized_features_[lhs][axis] <
                            normalized_features_[rhs][axis];
                   });

  const int node_index = static_cast<int>(tree_.size());
  tree_.push_back(KdNode{});
  tree_[static_cast<std::size_t>(node_index)].sample_index = (*indices)[middle];
  tree_[static_cast<std::size_t>(node_index)].axis = axis;
  tree_[static_cast<std::size_t>(node_index)].left =
      buildTree(indices, begin, middle, depth + 1);
  tree_[static_cast<std::size_t>(node_index)].right =
      buildTree(indices, middle + 1U, end, depth + 1);
  return node_index;
}

void ContactManifold::nearest(int node_index, const Vector6d &query,
                              std::size_t *best_index,
                              double *best_distance_squared) const {
  if (node_index < 0) {
    return;
  }
  const KdNode &node = tree_[static_cast<std::size_t>(node_index)];
  const Vector6d &sample = normalized_features_[node.sample_index];
  const double distance_squared = (query - sample).squaredNorm();
  if (distance_squared < *best_distance_squared) {
    *best_distance_squared = distance_squared;
    *best_index = node.sample_index;
  }

  const double difference = query[node.axis] - sample[node.axis];
  const int near_child = difference < 0.0 ? node.left : node.right;
  const int far_child = difference < 0.0 ? node.right : node.left;
  nearest(near_child, query, best_index, best_distance_squared);
  if (difference * difference < *best_distance_squared) {
    nearest(far_child, query, best_index, best_distance_squared);
  }
}

void ContactManifold::nearestK(
    int node_index, const Vector6d &query, std::size_t requested_count,
    std::vector<std::pair<double, std::size_t>> *heap) const {
  if (node_index < 0) {
    return;
  }
  const KdNode &node = tree_[static_cast<std::size_t>(node_index)];
  const Vector6d &sample = normalized_features_[node.sample_index];
  const std::pair<double, std::size_t> candidate{(query - sample).squaredNorm(),
                                                 node.sample_index};

  const auto rebuild_heap = [heap]() {
    std::make_heap(heap->begin(), heap->end());
  };
  if (heap->size() < requested_count) {
    heap->push_back(candidate);
    std::push_heap(heap->begin(), heap->end());
  } else if (candidate < heap->front()) {
    std::pop_heap(heap->begin(), heap->end());
    heap->back() = candidate;
    rebuild_heap();
  }

  const double difference = query[node.axis] - sample[node.axis];
  const int near_child = difference < 0.0 ? node.left : node.right;
  const int far_child = difference < 0.0 ? node.right : node.left;
  nearestK(near_child, query, requested_count, heap);
  if (heap->size() < requested_count ||
      difference * difference <= heap->front().first) {
    nearestK(far_child, query, requested_count, heap);
  }
}

ContactManifold::Vector6d ContactManifold::normalizedFeature(
    const Eigen::Matrix4d &transform_female_male) const {
  return space_assembly_common::lie_group::logTransform(transform_female_male)
      .cwiseQuotient(feature_scale_);
}

const ContactManifold::Vector6d &
ContactManifold::normalizedFeature(std::size_t index) const {
  if (index >= normalized_features_.size()) {
    throw std::out_of_range("contact manifold feature index is out of range");
  }
  return normalized_features_[index];
}

const Eigen::Matrix4d &ContactManifold::transform(std::size_t index) const {
  if (index >= transforms_.size()) {
    throw std::out_of_range("contact manifold transform index is out of range");
  }
  return transforms_[index];
}

std::vector<ContactManifold::Neighbor>
ContactManifold::nearestNeighbors(const Vector6d &query,
                                  std::size_t requested_count) const {
  if (requested_count == 0U || requested_count > normalized_features_.size()) {
    throw std::runtime_error("contact manifold KNN count is invalid");
  }
  std::vector<std::pair<double, std::size_t>> heap;
  heap.reserve(requested_count);
  nearestK(root_, query, requested_count, &heap);
  std::sort(heap.begin(), heap.end());

  std::vector<Neighbor> result;
  result.reserve(heap.size());
  for (const auto &entry : heap) {
    result.push_back(Neighbor{std::sqrt(entry.first), entry.second});
  }
  return result;
}

ContactManifold::Projection
ContactManifold::project(const Eigen::Matrix4d &transform_female_male) const {
  const Vector6d query = normalizedFeature(transform_female_male);
  std::size_t best_index = 0U;
  double best_distance_squared = std::numeric_limits<double>::infinity();
  nearest(root_, query, &best_index, &best_distance_squared);

  Projection result;
  result.transform = transforms_[best_index];
  result.distance = std::sqrt(best_distance_squared);
  result.index = best_index;
  return result;
}

} // namespace space_assembly_estimation
