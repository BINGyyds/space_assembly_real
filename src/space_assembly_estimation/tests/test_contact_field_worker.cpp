// Service-boundary tests of the C++ contact-field worker on synthetic inputs
// built from the frozen model's own offline poses (no ROS master needed).
//
//   test_contact_field_worker MODEL_ROOT RUNTIME_MANIFOLD_CSV

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>

#include <unistd.h>

#include "space_assembly_estimation/contact_field_model.h"
#include "space_assembly_estimation/contact_field_registration.h"
#include "space_assembly_estimation/contact_field_worker.h"
#include "space_assembly_estimation/kd_tree.h"

namespace estimation = space_assembly_estimation;
namespace cf = space_assembly_estimation::contact_field;
namespace lie = space_assembly_common::lie_group;

namespace {

int failures = 0;

void check(bool condition, const std::string &message) {
  if (!condition) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

const char *kBase = "test_taught_alignment";

estimation::RegisterContactField::Request registration(const estimation::TransformVector &observations,
                                                       const Eigen::Matrix4d &prior, const std::string &id,
                                                       const std::string &operation = "register_pose") {
  estimation::RegisterContactField::Request request;
  request.request_id = "r/" + id;
  request.run_id = "r";
  request.operation = operation;
  request.model_id = cf::kModelId;
  request.coordinate_convention = "base_T_male__base_T_target";
  request.target_definition = "taught_female_with_aligned_male_identity";
  request.units = "m_rad";
  request.base_frame_id = kBase;
  request.observation_count = static_cast<std::uint32_t>(observations.size());
  for (const Eigen::Matrix4d &observation : observations) {
    for (int i = 0; i < 16; ++i) request.observations_row_major.push_back(observation(i / 4, i % 4));
  }
  for (int i = 0; i < 16; ++i) request.prior_row_major[static_cast<std::size_t>(i)] = prior(i / 4, i % 4);
  return request;
}

estimation::EvaluateCaptureAnchor::Request anchor(const estimation::RegisterContactField::Request &request,
                                                  const estimation::RegisterContactField::Response &response,
                                                  const Eigen::Matrix4d &target) {
  estimation::EvaluateCaptureAnchor::Request result;
  result.request_id = request.request_id + "/anchor";
  result.registration_request_id = request.request_id;
  result.observation_token = response.observation_token;
  result.run_id = request.run_id;
  result.model_id = request.model_id;
  result.coordinate_convention = request.coordinate_convention;
  result.target_definition = request.target_definition;
  result.units = request.units;
  result.base_frame_id = request.base_frame_id;
  for (int i = 0; i < 16; ++i) result.applied_target_row_major[static_cast<std::size_t>(i)] = target(i / 4, i % 4);
  return result;
}

Eigen::Matrix4d estimateOf(const estimation::RegisterContactField::Response &response) {
  Eigen::Matrix4d matrix;
  for (int i = 0; i < 16; ++i) matrix(i / 4, i % 4) = response.estimate_row_major[static_cast<std::size_t>(i)];
  return matrix;
}

void testKdTree() {
  std::mt19937 engine(7);
  std::normal_distribution<double> normal;
  std::vector<double> points(5U * 500U);
  for (double &value : points) value = std::round(normal(engine) * 4.0) / 4.0;  // many exact ties
  const estimation::KdTree<5> tree(points);
  std::vector<estimation::KdTree<5>::Neighbor> found;
  for (int trial = 0; trial < 50; ++trial) {
    double query[5];
    for (double &value : query) value = normal(engine);
    tree.nearest(query, 37U, &found);
    std::vector<estimation::KdTree<5>::Neighbor> brute;
    for (std::size_t i = 0; i < 500U; ++i) {
      double squared = 0.0;
      for (int d = 0; d < 5; ++d) squared += (points[5U * i + d] - query[d]) * (points[5U * i + d] - query[d]);
      brute.push_back({squared, i});
    }
    std::sort(brute.begin(), brute.end());
    bool same = true;
    for (std::size_t i = 0; i < 37U; ++i) same = same && brute[i].index == found[i].index;
    check(same, "kd-tree must return the exact (distance, index) neighbours");
  }
}

} // namespace

int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "usage: test_contact_field_worker MODEL_ROOT RUNTIME_MANIFOLD_CSV\n";
    return 2;
  }
  testKdTree();
  const cf::ContactFieldModel model = cf::ContactFieldModel::load(argv[1]);
  check(cf::verifyRuntimeManifoldCsv(argv[2], model) <= 1e-12, "runtime CSV must match the frozen model");

  // Synthetic hardware-like input: offline contact poses seen from a known target.
  lie::Vector6d truth_twist;
  truth_twist << 0.40, -0.10, 0.30, 0.02, -0.01, 0.30;
  const Eigen::Matrix4d truth = lie::expTransform(truth_twist);
  estimation::TransformVector observations;
  for (std::size_t i = 0; i < model.size() && observations.size() < 400U; i += 37U) {
    observations.push_back(truth * model.transform(i));
  }
  lie::Vector6d bias;
  bias << 0.0015, -0.001, 0.0005, 0.004, -0.003, 0.005;
  const Eigen::Matrix4d prior = truth * lie::expTransform(bias);

  double clock = 0.0;
  cf::WorkerOptions options;
  options.base_frame = kBase;
  options.clock = [&clock] { return clock; };
  cf::ContactFieldWorker worker(model, options);

  const auto request = registration(observations, prior, "register");
  const auto response = worker.handle(request);
  check(response.success, "registration must succeed: " + response.error);
  check(response.iterations >= 1U && response.iterations <= 20U && response.registration_dof == 6U &&
            response.initial_guesses == 1U && response.observations == observations.size() &&
            response.solver_version == estimation::kPcfSolverVersion && !response.observation_token.empty(),
        "registration response fields");
  const Eigen::Matrix4d estimate = estimateOf(response);
  const lie::Vector6d error = lie::logTransform(truth.inverse() * estimate);
  check(error.head<3>().norm() < bias.head<3>().norm() && error.tail<3>().norm() < bias.tail<3>().norm(),
        "registration must reduce the prior error on its own offline poses");
  const auto anchor_request = anchor(request, response, estimate);
  const auto anchor_response = worker.handleAnchor(anchor_request);
  check(anchor_response.success, "anchor must succeed: " + anchor_response.error);
  check(anchor_response.information_coordinates == cf::kInformationCoordinates &&
            anchor_response.information_units == cf::kInformationUnits &&
            anchor_response.information_source == "applied_target" &&
            anchor_response.observations == observations.size(),
        "anchor response fields");
  bool same_target = true;
  for (std::size_t i = 0; i < 16U; ++i) {
    same_target = same_target && anchor_response.information_target_row_major[i] == anchor_request.applied_target_row_major[i];
  }
  check(same_target, "information must be evaluated at the applied target");
  check(!worker.handleAnchor(anchor_request).success, "a consumed observation token must be rejected");
  // A new registration, even a rejected one, invalidates the observation cache.
  check(!worker.handle(request).success, "a repeated request_id must be rejected");

  auto wrong_frame = registration(observations, prior, "frame");
  wrong_frame.base_frame_id = "other";
  check(!worker.handle(wrong_frame).success, "a different base frame must be rejected");
  auto wrong_contract = registration(observations, prior, "contract");
  wrong_contract.units = "mm_deg";
  check(!worker.handle(wrong_contract).success, "a contract mismatch must be rejected");
  check(!worker.handle(registration(observations, prior, "cmr", "register_cmr")).success,
        "CMR without a shared matrix bundle must be rejected");

  const auto prior_request = registration(observations, prior, "prior", "cache_prior");
  const auto prior_response = worker.handle(prior_request);
  check(prior_response.success && prior_response.iterations == 0U && prior_response.registration_dof == 0U &&
            estimateOf(prior_response) == prior,
        "RAC-only must return the unchanged visual prior");
  check(!worker.handleAnchor(anchor(prior_request, prior_response, estimate)).success,
        "RAC-only information must be at the visual prior");
  const auto prior_again = registration(observations, prior, "prior2", "cache_prior");
  const auto prior_again_response = worker.handle(prior_again);
  check(worker.handleAnchor(anchor(prior_again, prior_again_response, prior)).success,
        "RAC-only information at the visual prior");

  const auto late = registration(observations, prior, "late", "cache_prior");
  const auto late_response = worker.handle(late);
  clock += 61.0;
  check(!worker.handleAnchor(anchor(late, late_response, prior)).success, "an expired cache must be rejected");

  // Shared target matrix: collect (PCF, CMR and information) then reuse per role.
  char directory[] = "/tmp/contact_field_probe_XXXXXX";
  check(::mkdtemp(directory) != nullptr, "temporary probe directory");
  cf::WorkerOptions shared = options;
  shared.shared_probe_path = std::string(directory) + "/block/B03.json";
  shared.shared_block_id = "test_block";
  shared.bias_id = "B03";
  shared.configuration["experiment"]["value"] = 1.5;
  shared.shared_mode = "collect";
  shared.shared_variant = "pcf_compliance";
  {
    cf::ContactFieldWorker collector(model, shared);
    const auto collect = registration(observations, prior, "collect");
    const auto collected = collector.handle(collect);
    check(collected.success, "shared collection must succeed: " + collected.error);
    check(estimateOf(collected) == estimate, "shared PCF must equal the live PCF estimate");
  }
  shared.shared_mode = "reuse";
  shared.shared_variant = "cmr_rac";
  {
    cf::ContactFieldWorker reuse(model, shared);
    const auto cmr_request = registration(observations, prior, "cmr", "register_cmr");
    const auto cmr = reuse.handle(cmr_request);
    check(cmr.success && cmr.solver_version == cf::kCmrSolverVersion && cmr.iterations >= 1U &&
              cmr.iterations <= 100U,
          "shared CMR reuse: " + cmr.error);
    const auto cmr_anchor = reuse.handleAnchor(anchor(cmr_request, cmr, estimateOf(cmr)));
    check(cmr_anchor.success, "shared CMR information: " + cmr_anchor.error);
    check(!reuse.handle(registration(observations, prior, "pose", "register_pose")).success,
          "a CMR capture must not request PCF registration");
    estimation::TransformVector changed = observations;
    changed.pop_back();
    check(!reuse.handle(registration(changed, prior, "changed", "register_cmr")).success,
          "changed shared observations must be rejected");
  }
  shared.shared_variant = "rac_only";
  {
    cf::ContactFieldWorker reuse(model, shared);
    const auto unchanged = reuse.handle(registration(observations, prior, "rac", "cache_prior"));
    check(unchanged.success && estimateOf(unchanged) == prior, "shared RAC-only returns the visual prior");
  }
  shared.configuration["experiment"]["value"] = 2.5;
  bool rejected = false;
  try {
    cf::ContactFieldWorker mismatch(model, shared);
  } catch (const std::exception &) {
    rejected = true;
  }
  check(rejected, "a probe from another configuration must be rejected");
  shared.shared_mode = "collect";
  shared.shared_variant = "pcf_compliance";
  rejected = false;
  try {
    cf::ContactFieldWorker overwrite(model, shared);
  } catch (const std::exception &) {
    rejected = true;
  }
  check(rejected, "an existing probe must never be overwritten");
  check(std::system((std::string("rm -rf '") + directory + "'").c_str()) == 0, "remove temporary probes");

  if (failures != 0) {
    std::cerr << failures << " contact-field worker check(s) failed\n";
    return 1;
  }
  std::cout << "contact-field worker: all checks passed\n";
  return 0;
}
