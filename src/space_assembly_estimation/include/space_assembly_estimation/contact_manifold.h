#pragma once

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include <space_assembly_common/geometry.h>

namespace space_assembly_estimation {

class ContactManifold {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  struct Projection {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    double distance = 0.0;
    std::size_t index = 0U;
  };

  struct Neighbor {
    double distance = 0.0;
    std::size_t index = 0U;
  };

  static ContactManifold loadCsv(const std::string &path);

  std::size_t size() const noexcept { return transforms_.size(); }
  std::size_t sourceSampleCount() const noexcept {
    return source_sample_count_;
  }
  const space_assembly_common::lie_group::Vector6d &featureScale() const {
    return feature_scale_;
  }

  space_assembly_common::lie_group::Vector6d
  normalizedFeature(const Eigen::Matrix4d &transform_female_male) const;
  const space_assembly_common::lie_group::Vector6d &
  normalizedFeature(std::size_t index) const;
  const Eigen::Matrix4d &transform(std::size_t index) const;
  std::vector<Neighbor>
  nearestNeighbors(const space_assembly_common::lie_group::Vector6d &query,
                   std::size_t requested_count) const;

  Projection project(const Eigen::Matrix4d &transform_female_male) const;

private:
  using Vector6d = space_assembly_common::lie_group::Vector6d;
  using TransformVector =
      std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>;
  using FeatureVector =
      std::vector<Vector6d, Eigen::aligned_allocator<Vector6d>>;

  struct KdNode {
    std::size_t sample_index = 0U;
    int axis = 0;
    int left = -1;
    int right = -1;
  };

  int buildTree(std::vector<std::size_t> *indices, std::size_t begin,
                std::size_t end, int depth);
  void nearest(int node_index, const Vector6d &query, std::size_t *best_index,
               double *best_distance_squared) const;
  void nearestK(int node_index, const Vector6d &query,
                std::size_t requested_count,
                std::vector<std::pair<double, std::size_t>> *heap) const;

  TransformVector transforms_;
  FeatureVector normalized_features_;
  Vector6d feature_scale_ = Vector6d::Ones();
  std::vector<KdNode> tree_;
  int root_ = -1;
  std::size_t source_sample_count_ = 0U;
};

} // namespace space_assembly_estimation
