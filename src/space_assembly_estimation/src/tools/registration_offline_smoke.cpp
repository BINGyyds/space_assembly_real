#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include <space_assembly_common/geometry.h>

#include "space_assembly_estimation/contact_manifold.h"
#include "space_assembly_estimation/registration.h"

namespace {

namespace estimation = space_assembly_estimation;
namespace lie = space_assembly_common::lie_group;

constexpr double kPi = 3.14159265358979323846;

std::pair<double, double> errorNorms(const Eigen::Matrix4d &estimate,
                                     const Eigen::Matrix4d &truth) {
  const lie::Vector6d error = lie::logTransform(truth.inverse() * estimate);
  return {error.head<3>().norm(), error.tail<3>().norm()};
}

void verifyKnn(const estimation::ContactManifold &manifold) {
  const std::size_t query_count = std::min<std::size_t>(10U, manifold.size());
  const std::size_t neighbors = std::min<std::size_t>(20U, manifold.size());
  for (std::size_t query_index = 0U; query_index < query_count; ++query_index) {
    const lie::Vector6d query = manifold.normalizedFeature(query_index);
    const auto tree_neighbors = manifold.nearestNeighbors(query, neighbors);
    std::vector<std::pair<double, std::size_t>> brute_force;
    brute_force.reserve(manifold.size());
    for (std::size_t sample = 0U; sample < manifold.size(); ++sample) {
      brute_force.emplace_back(
          (query - manifold.normalizedFeature(sample)).squaredNorm(), sample);
    }
    std::sort(brute_force.begin(), brute_force.end());
    for (std::size_t rank = 0U; rank < neighbors; ++rank) {
      if (tree_neighbors[rank].index != brute_force[rank].second ||
          std::abs(tree_neighbors[rank].distance -
                   std::sqrt(brute_force[rank].first)) > 1.0e-12) {
        throw std::runtime_error("KDTree KNN result differs from brute force");
      }
    }
  }
}

} // namespace

int main(int argc, char **argv) {
  try {
    if (argc < 2 || argc > 3) {
      throw std::runtime_error(
          "usage: registration_offline_smoke MANIFOLD_CSV [SAMPLE_COUNT]");
    }
    const estimation::ContactManifold manifold =
        estimation::ContactManifold::loadCsv(argv[1]);
    verifyKnn(manifold);
    const std::size_t requested = std::min<std::size_t>(
        argc >= 3 ? std::stoul(argv[2]) : 600U, manifold.size());
    if (requested < 100U) {
      throw std::runtime_error("SAMPLE_COUNT must be at least 100");
    }
    estimation::TransformVector raw_observations;
    raw_observations.reserve(2U * requested);
    for (std::size_t output = 0U; output < requested; ++output) {
      const std::size_t source =
          requested == 1U ? 0U
                          : output * (manifold.size() - 1U) / (requested - 1U);
      // 人为插入完全重复帧，验证新数据链不会把静止高频采样重复计权。
      raw_observations.push_back(manifold.transform(source));
      raw_observations.push_back(manifold.transform(source));
    }
    const estimation::TransformVector observations =
        estimation::filterObservationsByPoseChange(raw_observations, 0.0001,
                                                   0.02 * kPi / 180.0);
    if (observations.size() < 100U ||
        observations.size() >= raw_observations.size()) {
      throw std::runtime_error("pose-change observation filter is invalid");
    }

    const Eigen::Matrix4d truth = Eigen::Matrix4d::Identity();
    lie::Vector6d initial_delta;
    initial_delta << 0.002, -0.002, 0.0, 0.5 * kPi / 180.0, -0.5 * kPi / 180.0,
        1.0 * kPi / 180.0;
    const Eigen::Matrix4d initial = truth * lie::expTransform(initial_delta);

    estimation::LocalNormalRegistrationOptions shared_normal_options;
    shared_normal_options.knn_neighbors = 80U;
    estimation::LocalNormalRegistrationOptions symmetric_options =
        shared_normal_options;
    // 论文基线给足迭代预算；其余尺度、步长与收敛阈值仍与NR-CMR一致。
    symmetric_options.iterations = 100U;
    const auto symmetric_start = std::chrono::steady_clock::now();
    const estimation::RegistrationResult symmetric =
        estimation::estimateFemalePoseSymmetricCmr(observations, initial,
                                                   manifold, symmetric_options);
    const double symmetric_time =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      symmetric_start)
            .count();
    const auto local_start = std::chrono::steady_clock::now();
    const estimation::RegistrationResult local =
        estimation::estimateFemalePoseLocalNormal(
            observations, initial, manifold, shared_normal_options);
    const double local_time =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      local_start)
            .count();
    const auto initial_error = errorNorms(initial, truth);
    const auto symmetric_error =
        errorNorms(symmetric.transform_base_female, truth);
    const auto local_error = errorNorms(local.transform_base_female, truth);
    const double radians_to_degrees = 180.0 / kPi;
    std::cout << "raw_observations=" << raw_observations.size()
              << ",processed_observations=" << observations.size()
              << ",knn_check=passed\n"
              << std::fixed << std::setprecision(6)
              << "backend,translation_error_mm,rotation_error_deg,iterations,"
                 "loss_initial,loss_final,quality,inliers,compute_time_s\n"
              << "initial," << 1000.0 * initial_error.first << ','
              << radians_to_degrees * initial_error.second
              << ",0,nan,nan,0,0,0\n"
              << "symmetric_cmr_single_start," << 1000.0 * symmetric_error.first
              << ',' << radians_to_degrees * symmetric_error.second << ','
              << symmetric.iterations << ",nan,"
              << symmetric.mean_projection_distance << ','
              << symmetric.quality_observation_count << ','
              << symmetric.inlier_observation_count << ',' << symmetric_time
              << '\n'
              << "local_normal," << 1000.0 * local_error.first << ','
              << radians_to_degrees * local_error.second << ','
              << local.iterations << ',' << local.robust_loss_initial << ','
              << local.robust_loss_final << ','
              << local.quality_observation_count << ','
              << local.inlier_observation_count << ',' << local_time << '\n';
    if (!symmetric.transform_base_female.allFinite() ||
        !std::isfinite(symmetric.mean_projection_distance) ||
        symmetric.quality_observation_count != observations.size() ||
        symmetric.inlier_observation_count != observations.size() ||
        !local.sufficient_quality ||
        !(local.robust_loss_final <= local.robust_loss_initial)) {
      return 2;
    }
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "registration_offline_smoke: " << error.what() << '\n';
    return 1;
  }
}
