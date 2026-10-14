#include "space_assembly_estimation/contact_field_worker.h"

#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <map>
#include <random>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <Eigen/Eigenvalues>

namespace space_assembly_estimation {
namespace contact_field {
namespace {

namespace lie = space_assembly_common::lie_group;

constexpr std::size_t kMaxRequestIdentities = 4096U;
constexpr const char *kProbeSchema = "shared_target_matrix_probe_v1";
constexpr const char *kInformationPolicy = "same_observations_at_each_adopted_target";
constexpr const char *kCoordinate = "target-local RIGHT twist [x,y,z,rx,ry,rz], translation m and rotation rad";
constexpr const char *kResidualUnit = "standardized chart height, dimensionless";
constexpr const char *kMatrixUnits =
    "translation-translation 1/m^2; translation-rotation 1/(m rad); rotation-rotation 1/rad^2";
constexpr const char *kFrozen = "K60 membership/local plane; offline H and lambda; Huber weights at estimate";

using Matrix6d = Eigen::Matrix<double, 6, 6>;

// Fixed request contract: no implicit frame/model conversion is performed.
const std::map<std::string, std::string> &contract() {
  static const std::map<std::string, std::string> fields = {
      {"model_id", kModelId},
      {"coordinate_convention", "base_T_male__base_T_target"},
      {"target_definition", "taught_female_with_aligned_male_identity"},
      {"units", "m_rad"}};
  return fields;
}

// Capture role of each experiment variant inside a shared target-matrix block.
std::string sharedRole(const std::string &variant) {
  if (variant == "pcf_compliance" || variant == "pcf_rac") return "pcf";
  if (variant == "cmr_rac") return "cmr";
  if (variant == "rac_only") return "prior";
  throw std::runtime_error("experiment variant has no shared capture role: " + variant);
}

std::string digest(const Json::Value &value) { return sha256Hex(canonicalJson(value)); }

Json::Value parseJsonText(const std::string &text, const std::string &label) {
  Json::CharReaderBuilder builder;
  builder["rejectDupKeys"] = true;
  Json::Value value;
  std::string errors;
  std::istringstream stream(text);
  if (!Json::parseFromStream(builder, stream, &value, &errors)) {
    throw std::runtime_error("invalid JSON in " + label + ": " + errors);
  }
  return value;
}

Json::Value finiteOrNull(double value) { return std::isfinite(value) ? Json::Value(value) : Json::Value(); }

template <typename Matrix>
Json::Value nestedJson(const Matrix &matrix) {
  Json::Value rows(Json::arrayValue);
  for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
    Json::Value values(Json::arrayValue);
    for (Eigen::Index column = 0; column < matrix.cols(); ++column) values.append(matrix(row, column));
    rows.append(values);
  }
  return rows;
}

template <typename Vector>
Json::Value flatJson(const Vector &vector) {
  Json::Value values(Json::arrayValue);
  for (Eigen::Index i = 0; i < vector.size(); ++i) values.append(vector[i]);
  return values;
}

Json::Value rowMajorJson(const Eigen::Matrix4d &matrix) {
  Json::Value values(Json::arrayValue);
  for (int i = 0; i < 16; ++i) values.append(matrix(i / 4, i % 4));
  return values;
}

template <typename Array>
Eigen::Matrix4d matrixFromRowMajor(const Array &values) {
  Eigen::Matrix4d matrix;
  for (int i = 0; i < 16; ++i) matrix(i / 4, i % 4) = values[static_cast<std::size_t>(i)];
  return matrix;
}

Eigen::Matrix4d matrixFromJson(const Json::Value &value, const std::string &label) {
  // Accepts 16 row-major values or a 4 x 4 nested list.
  Eigen::Matrix4d matrix;
  if (value.isArray() && value.size() == 16U) {
    for (Json::ArrayIndex i = 0; i < 16U; ++i) matrix(i / 4, i % 4) = value[i].asDouble();
  } else if (value.isArray() && value.size() == 4U) {
    for (Json::ArrayIndex row = 0; row < 4U; ++row) {
      if (!value[row].isArray() || value[row].size() != 4U) throw std::runtime_error(label + ": 4 x 4 required");
      for (Json::ArrayIndex column = 0; column < 4U; ++column) matrix(row, column) = value[row][column].asDouble();
    }
  } else {
    throw std::runtime_error(label + ": 4 x 4 matrix required");
  }
  return matrix;
}

Matrix6d informationFromJson(const Json::Value &value) {
  if (!value.isArray() || value.size() != 6U) throw std::runtime_error("information must be 6 x 6");
  Matrix6d matrix;
  for (Json::ArrayIndex row = 0; row < 6U; ++row) {
    if (!value[row].isArray() || value[row].size() != 6U) throw std::runtime_error("information must be 6 x 6");
    for (Json::ArrayIndex column = 0; column < 6U; ++column) matrix(row, column) = value[row][column].asDouble();
  }
  return matrix;
}

// Information must be finite, symmetric and PSD in 1 mm / 1 degree units.
void validateInformationMatrix(const Matrix6d &information) {
  if (!information.allFinite() || (information - information.transpose()).cwiseAbs().maxCoeff() > 1e-10) {
    throw std::runtime_error("information must be finite symmetric 6x6");
  }
  const Eigen::Matrix<double, 6, 1> scale = informationParameterScale();
  const Matrix6d normalized = scale.asDiagonal() * information * scale.asDiagonal();
  const Eigen::SelfAdjointEigenSolver<Matrix6d> solver(normalized, Eigen::EigenvaluesOnly);
  if (solver.eigenvalues().minCoeff() < -1e-10 * std::max(1.0, normalized.norm())) {
    throw std::runtime_error("information is not PSD in physical scaled coordinates");
  }
}

void validateSupport(const Json::Value &support, std::size_t observations) {
  if (support["observations"].asUInt64() != observations || !support["all_observations_retained"].asBool() ||
      support["runtime_query_K"].asUInt64() != kNeighbors) {
    throw std::runtime_error("information changed frozen observation set or K");
  }
}

Json::Value supportJson(const Information &info, double blend_weight) {
  Json::Value support(Json::objectValue);
  support["observations"] = static_cast<Json::UInt64>(info.observations);
  support["all_observations_retained"] = true;
  support["runtime_query_K"] = static_cast<Json::UInt64>(kNeighbors);
  support["local_single_valid_count"] = static_cast<Json::UInt64>(info.local_valid_count);
  support["H_only_fallback_count"] = static_cast<Json::UInt64>(info.observations - info.local_valid_count);
  support["eligible_normals_per_neighborhood_min"] = static_cast<Json::UInt64>(info.eligible_min);
  support["eligible_normals_per_neighborhood_median"] = info.eligible_median;
  support["neighborhood_radius_max"] = info.radius_max;
  support["neighborhood_radius_median"] = info.radius_median;
  support["fraction_radius_above_1_5"] = info.fraction_radius_above_1_5;
  support["radius_1_5_is_diagnostic_only"] = true;
  support["solver_support_mode"] = "all";
  support["huber_transition_standardized_height"] = 0.1;
  support["blend_lambda"] = blend_weight;
  support["weight_effective_count"] = info.weight_effective_count;
  support["normalized_residual_rms"] = info.residual_rms;
  support["reliability_certified"] = false;
  support["covariance_interpretation"] = false;
  return support;
}

Json::Value informationJson(const Information &info, const Eigen::Matrix4d &target, double blend_weight) {
  Eigen::Matrix<double, 5, 5> information5;
  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 5; ++j) information5(i, j) = info.information(kPlaneAxes[i], kPlaneAxes[j]);
  }
  Json::Value value(Json::objectValue);
  value["information_target6"] = nestedJson(info.information);
  value["information_target5"] = nestedJson(information5);
  value["jacobian_target6"] = nestedJson(info.jacobian);
  value["residual"] = flatJson(info.residual);
  value["weights"] = flatJson(info.weights);
  value["estimate_B_F"] = nestedJson(target);
  value["support"] = supportJson(info, blend_weight);
  value["diagnostic_scaled_singular_values"] = flatJson(info.scaled_singular_values);
  value["diagnostic_scaled_rank6"] = info.scaled_rank;
  value["diagnostic_parameter_scale6"] = flatJson(informationParameterScale());
  value["coordinate"] = kCoordinate;
  value["residual_unit"] = kResidualUnit;
  value["matrix_units"] = kMatrixUnits;
  value["frozen"] = kFrozen;
  value["not_covariance"] = true;
  value["truth_used"] = false;
  return value;
}

RegisterContactField::Response responseFromJson(const Json::Value &value) {
  RegisterContactField::Response response;
  response.request_id = value["request_id"].asString();
  response.operation = value["operation"].asString();
  response.run_id = value["run_id"].asString();
  response.model_id = value["model_id"].asString();
  response.base_frame_id = value["base_frame_id"].asString();
  response.success = value["success"].asBool();
  response.error = value["error"].asString();
  const Eigen::Matrix4d estimate = matrixFromJson(value["estimate_row_major"], "estimate_row_major");
  for (int i = 0; i < 16; ++i) response.estimate_row_major[static_cast<std::size_t>(i)] = estimate(i / 4, i % 4);
  response.solver_seconds = value["solver_seconds"].asDouble();
  response.processing_seconds = value["processing_seconds"].asDouble();
  response.observations = value["observations"].asUInt();
  response.iterations = value["iterations"].asUInt();
  response.solver_version = value["solver_version"].asString();
  response.registration_dof = value["registration_dof"].asUInt();
  response.initial_guesses = value["initial_guesses"].asUInt();
  response.final_rank = value["final_rank"].asUInt();
  response.condition_is_finite = value["condition_is_finite"].asBool();
  response.final_condition = value["final_condition"].asDouble();
  response.final_loss = value["final_loss"].asDouble();
  response.diagnostics_json = value["diagnostics_json"].asString();
  return response;
}

template <typename Request>
void validateIdentity(const Request &request, const std::string &base_frame) {
  static const std::regex run_pattern("[A-Za-z0-9_./:-]{1,96}");
  static const std::regex request_pattern("[A-Za-z0-9_./:-]{1,128}");
  if (!std::regex_match(request.run_id, run_pattern)) throw std::runtime_error("run_id is missing or malformed");
  if (!std::regex_match(request.request_id, request_pattern) ||
      request.request_id.compare(0, request.run_id.size() + 1U, request.run_id + "/") != 0) {
    throw std::runtime_error("request_id must be a valid ID bound to run_id");
  }
  if (request.base_frame_id != base_frame) {
    throw std::runtime_error("base_frame_id differs from configured robot base");
  }
  const std::map<std::string, std::string> fields = {
      {"model_id", request.model_id},
      {"coordinate_convention", request.coordinate_convention},
      {"target_definition", request.target_definition},
      {"units", request.units}};
  for (const auto &field : contract()) {
    if (fields.at(field.first) != field.second) throw std::runtime_error("contract mismatch: " + field.first);
  }
}

std::string randomToken() {
  static thread_local std::mt19937_64 engine(std::random_device{}());
  std::ostringstream token;
  token << std::hex << std::setfill('0') << std::setw(16) << engine() << std::setw(16) << engine();
  return token.str();
}

// Creates every missing directory of an absolute path.
void makeDirectories(const std::string &directory) {
  for (std::size_t slash = directory.find('/', 1U); slash != std::string::npos;
       slash = directory.find('/', slash + 1U)) {
    ::mkdir(directory.substr(0, slash).c_str(), 0775);
  }
  if (::mkdir(directory.c_str(), 0775) != 0 && errno != EEXIST) {
    throw std::runtime_error("cannot create shared probe directory " + directory);
  }
}

std::string readTextFile(const std::string &path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) throw std::runtime_error("cannot read " + path);
  return std::string((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
}

} // namespace

std::string canonicalJson(const Json::Value &value) {
  Json::StreamWriterBuilder builder;
  builder["indentation"] = "";
  builder["commentStyle"] = "None";
  builder["enableYAMLCompatibility"] = false;
  builder["dropNullPlaceholders"] = false;
  builder["useSpecialFloats"] = false;
  return Json::writeString(builder, value);
}

// One immutable observation/estimation bundle per target-matrix block.
class SharedProbe {
public:
  SharedProbe(const WorkerOptions &options, const std::string &manifest_text)
      : path_(options.shared_probe_path), mode_(options.shared_mode) {
    static const std::regex bias_pattern("B(0[0-9]|1[0-2])");
    if (path_.empty() || path_.front() != '/' || (mode_ != "collect" && mode_ != "reuse") ||
        options.shared_block_id.empty() || !std::regex_match(options.bias_id, bias_pattern)) {
      throw std::runtime_error("invalid shared probe path/mode/block/bias");
    }
    identity_["schema"] = kProbeSchema;
    identity_["block_id"] = options.shared_block_id;
    identity_["bias_id"] = options.bias_id;
    identity_["base_frame"] = options.base_frame;
    identity_["configuration_digest"] = digest(options.configuration);
    identity_["model_digest"] = digest(parseJsonText(manifest_text, "model_manifest.json"));
    identity_["K"] = static_cast<Json::UInt64>(kNeighbors);
    identity_["initial_guesses"] = 1;
    identity_["information_policy"] = kInformationPolicy;
    struct stat status {};
    if (mode_ == "collect" && ::stat(path_.c_str(), &status) == 0) {
      throw std::runtime_error("shared probe exists; cannot overwrite frozen observations");
    }
    if (mode_ == "reuse") read();
  }

  const std::string &mode() const { return mode_; }

  Json::Value read() const {
    const Json::Value record = parseJsonText(readTextFile(path_), path_);
    const Json::Value &content = record["content"];
    if (record["content_digest"].asString() != digest(content) ||
        canonicalJson(content["identity"]) != canonicalJson(identity_)) {
      throw std::runtime_error("shared probe identity/configuration/model/content mismatch");
    }
    return content;
  }

  Json::Value publish(const TransformVector &observations, const Eigen::Matrix4d &prior, const Json::Value &responses,
                      const Json::Value &information, const std::string &request_id) const {
    if (mode_ != "collect") throw std::runtime_error("only collection can publish a shared probe");
    Json::Value content(Json::objectValue);
    content["identity"] = identity_;
    content["observations_row_major"] = Json::Value(Json::arrayValue);
    for (const Eigen::Matrix4d &observation : observations) {
      content["observations_row_major"].append(rowMajorJson(observation));
    }
    content["prior_row_major"] = rowMajorJson(prior);
    content["responses"] = responses;
    content["information"] = information;
    content["source_request_id"] = request_id;
    Json::Value record(Json::objectValue);
    record["content"] = content;
    record["content_digest"] = digest(content);
    const std::string text = canonicalJson(record) + "\n";

    const std::string directory = path_.substr(0, path_.find_last_of('/'));
    if (!directory.empty()) makeDirectories(directory);
    std::string temporary = directory + "/.probe-XXXXXX";
    const int descriptor = ::mkstemp(&temporary[0]);
    if (descriptor < 0) throw std::runtime_error("cannot create temporary shared probe");
    bool written = static_cast<std::size_t>(::write(descriptor, text.data(), text.size())) == text.size();
    written = written && ::fsync(descriptor) == 0;
    ::close(descriptor);
    // link() is atomic and never replaces an existing bundle.
    const bool linked = written && ::link(temporary.c_str(), path_.c_str()) == 0;
    ::unlink(temporary.c_str());
    if (!linked) throw std::runtime_error("cannot publish shared probe " + path_);
    return content;
  }

  Json::Value matched(const TransformVector &observations, const Eigen::Matrix4d &prior) const {
    const Json::Value content = read();
    const Json::Value &saved = content["observations_row_major"];
    bool same = saved.isArray() && saved.size() == observations.size();
    for (Json::ArrayIndex i = 0; same && i < saved.size(); ++i) {
      same = saved[i].size() == 16U;
      for (Json::ArrayIndex j = 0; same && j < 16U; ++j) {
        same = saved[i][j].asDouble() == observations[i](static_cast<int>(j / 4U), static_cast<int>(j % 4U));
      }
    }
    if (!same || (matrixFromJson(content["prior_row_major"], "prior_row_major") - prior).cwiseAbs().maxCoeff() > 1e-12) {
      throw std::runtime_error("shared observations or visual prior changed");
    }
    return content;
  }

  Json::Value diagnostics(const Json::Value &content) const {
    Json::Value value(Json::objectValue);
    value["shared_block_id"] = identity_["block_id"];
    value["shared_probe_path"] = path_;
    value["shared_probe_digest"] = digest(content);
    value["source_request_id"] = content["source_request_id"];
    value["shared_observations"] = true;
    value["registration_recomputed"] = false;
    value["information_policy"] = kInformationPolicy;
    return value;
  }

private:
  std::string path_;
  std::string mode_;
  Json::Value identity_{Json::objectValue};
};

struct ContactFieldWorker::Cache {
  std::string registration_request_id;
  std::string token;
  std::string run_id;
  std::string model_id;
  std::string base_frame_id;
  std::string operation;
  TransformVector observations;
  Eigen::Matrix4d prior = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d selected_target = Eigen::Matrix4d::Identity();
  double chain_started = 0.0;
  double created = 0.0;
};

ContactFieldWorker::ContactFieldWorker(const ContactFieldModel &model, WorkerOptions options)
    : model_(model), options_(std::move(options)) {
  if (!std::isfinite(options_.request_timeout_s) || options_.request_timeout_s < 1.0 ||
      options_.request_timeout_s > 60.0) {
    throw std::runtime_error("request_timeout_s must lie in [1,60]");
  }
  if (!std::isfinite(options_.cache_ttl_s) || options_.cache_ttl_s <= 0.0) {
    throw std::runtime_error("positive finite cache_ttl_s required");
  }
  if (!options_.shared_mode.empty()) {
    shared_probe_ = std::make_unique<SharedProbe>(options_, model_.manifestText());
    // Only collection solves CMR; reuse returns the frozen bundle results.
    if (options_.shared_mode == "collect") cmr_ = std::make_unique<SymmetricCmr>(model_);
  }
}

ContactFieldWorker::~ContactFieldWorker() = default;

double ContactFieldWorker::now() const {
  if (options_.clock) return options_.clock();
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

Json::Value ContactFieldWorker::processPcf(const RegisterContactField::Request &request,
                                           const TransformVector &observations, const Eigen::Matrix4d &prior) const {
  const double started = now();
  requireSe3(prior, "prior_base_target");
  const ObservationGate gate = validateObservations(observations);
  const double solver_started = now();
  const PcfResult result = estimatePcf(model_, observations, prior);
  const double solver_seconds = now() - solver_started;
  requireSe3(result.estimate_base_target, "estimate_base_target");
  const std::vector<PcfIteration> &history = result.history;
  if (history.empty() || history.size() > static_cast<std::size_t>(kPcfIterations)) {
    throw std::runtime_error("Invalid solver history length");
  }
  for (std::size_t i = 0; i < history.size(); ++i) {
    if (!std::isfinite(history[i].loss) || history[i].loss < 0.0 ||
        (i > 0U && history[i].loss - history[i - 1U].loss > 1e-12)) {
      throw std::runtime_error("Invalid or nonmonotonic accepted solver losses");
    }
    if (history[i].used != observations.size()) {
      throw std::runtime_error("Frozen all-observation solver changed its sample set");
    }
  }
  const PcfIteration &final = history.back();
  Json::Value diagnostics(Json::objectValue);
  diagnostics["observations"] = static_cast<Json::UInt64>(observations.size());
  diagnostics["distinct_exact_matrices"] = static_cast<Json::UInt64>(gate.distinct);
  diagnostics["translation_coverage_m"] = gate.translation_coverage;
  diagnostics["rotation_coverage_rad"] = gate.rotation_coverage;
  diagnostics["iterations"] = static_cast<Json::UInt64>(history.size());
  diagnostics["reached_iteration_budget"] = history.size() == static_cast<std::size_t>(kPcfIterations);
  int accepted = 0;
  Json::Value records(Json::arrayValue);
  for (const PcfIteration &iteration : history) {
    accepted += iteration.accepted ? 1 : 0;
    Json::Value record(Json::objectValue);
    record["iteration"] = iteration.iteration;
    record["loss"] = iteration.loss;
    record["accepted"] = iteration.accepted;
    record["rank"] = iteration.rank;
    record["condition"] = finiteOrNull(iteration.condition);
    record["used"] = static_cast<Json::UInt64>(iteration.used);
    record["two_sheet_fraction"] = 0.0;
    record["mean_neighborhood_radius"] = iteration.mean_neighborhood_radius;
    records.append(record);
  }
  diagnostics["accepted_iterations"] = accepted;
  diagnostics["final_loss"] = final.loss;
  diagnostics["final_rank"] = final.rank;
  diagnostics["final_condition"] = finiteOrNull(final.condition);
  diagnostics["condition_is_finite"] = std::isfinite(final.condition);
  diagnostics["rank_deficient"] = final.rank < 6;
  diagnostics["solver_version"] = kPcfSolverVersion;
  diagnostics["registration_dof"] = 6;
  diagnostics["initial_guesses"] = 1;
  diagnostics["final_mean_neighborhood_radius"] = final.mean_neighborhood_radius;
  diagnostics["input_gate_passed"] = true;
  diagnostics["numeric_result_valid"] = true;
  diagnostics["pose_accuracy_certified"] = false;
  diagnostics["correction_limits_applied"] = false;
  diagnostics["history"] = records;

  Json::Value values(Json::objectValue);
  values["request_id"] = request.request_id;
  values["operation"] = request.operation;
  values["run_id"] = request.run_id;
  values["model_id"] = request.model_id;
  values["base_frame_id"] = request.base_frame_id;
  values["success"] = true;
  values["error"] = "";
  values["estimate_row_major"] = rowMajorJson(result.estimate_base_target);
  values["solver_seconds"] = solver_seconds;
  values["processing_seconds"] = now() - started;
  values["observations"] = static_cast<Json::UInt64>(observations.size());
  values["iterations"] = static_cast<Json::UInt64>(history.size());
  values["solver_version"] = kPcfSolverVersion;
  values["registration_dof"] = 6;
  values["initial_guesses"] = 1;
  values["final_rank"] = final.rank;
  values["condition_is_finite"] = std::isfinite(final.condition);
  values["final_condition"] = std::isfinite(final.condition) ? final.condition : 0.0;
  values["final_loss"] = final.loss;
  values["diagnostics_json"] = canonicalJson(diagnostics);
  return values;
}

Json::Value ContactFieldWorker::sharedValues(const RegisterContactField::Request &request,
                                             const TransformVector &observations, const Eigen::Matrix4d &prior) {
  SharedProbe &probe = *shared_probe_;
  Json::Value content;
  std::string role;
  if (probe.mode() == "collect") {
    if (request.operation != "register_pose" || options_.shared_variant != "pcf_compliance") {
      throw std::runtime_error("collection must use PCF without capture");
    }
    const Json::Value pcf = processPcf(request, observations, prior);
    const double started = now();
    const CmrResult symmetric = cmr_->solve(observations, prior);
    const double cmr_seconds = now() - started;
    requireSe3(symmetric.estimate_base_target, "shared CMR target");
    if (symmetric.history.empty() || symmetric.history.size() > static_cast<std::size_t>(kCmrIterations)) {
      throw std::runtime_error("invalid CMR iteration history");
    }
    Json::Value cmr_history(Json::arrayValue);
    for (const CmrIteration &iteration : symmetric.history) {
      Json::Value record(Json::objectValue);
      record["iteration"] = iteration.iteration;
      record["step_translation"] = iteration.step_translation;
      record["step_rotation"] = iteration.step_rotation;
      cmr_history.append(record);
    }
    Json::Value cmr_diagnostics(Json::objectValue);
    cmr_diagnostics["cmr_history"] = cmr_history;
    cmr_diagnostics["runtime_query_K"] = static_cast<Json::UInt64>(kNeighbors);
    cmr_diagnostics["initial_guesses"] = 1;
    cmr_diagnostics["registration_dof"] = 6;
    cmr_diagnostics["cmr_loss_and_rank_available"] = false;
    Json::Value cmr = pcf;
    cmr["estimate_row_major"] = rowMajorJson(symmetric.estimate_base_target);
    cmr["solver_seconds"] = cmr_seconds;
    cmr["iterations"] = static_cast<Json::UInt64>(symmetric.history.size());
    cmr["solver_version"] = kCmrSolverVersion;
    cmr["final_rank"] = 0;
    cmr["condition_is_finite"] = false;
    cmr["final_condition"] = 0.0;
    cmr["final_loss"] = 0.0;
    cmr["diagnostics_json"] = canonicalJson(cmr_diagnostics);
    Json::Value prior_diagnostics(Json::objectValue);
    prior_diagnostics["registration_executed"] = false;
    prior_diagnostics["information_at"] = "visual_prior";
    Json::Value unchanged = pcf;
    unchanged["estimate_row_major"] = rowMajorJson(prior);
    unchanged["solver_seconds"] = 0.0;
    unchanged["iterations"] = 0;
    unchanged["registration_dof"] = 0;
    unchanged["initial_guesses"] = 0;
    unchanged["final_rank"] = 0;
    unchanged["condition_is_finite"] = false;
    unchanged["final_condition"] = 0.0;
    unchanged["final_loss"] = 0.0;
    unchanged["diagnostics_json"] = canonicalJson(prior_diagnostics);
    Json::Value responses(Json::objectValue);
    responses["pcf"] = pcf;
    responses["cmr"] = cmr;
    responses["prior"] = unchanged;
    // The same observations at each role's adopted target.
    Json::Value information(Json::objectValue);
    for (const std::string &name : responses.getMemberNames()) {
      const Eigen::Matrix4d target = matrixFromJson(responses[name]["estimate_row_major"], "role target");
      const Information info = extractInformation(model_, observations, target);
      validateInformationMatrix(info.information);
      information[name] = informationJson(info, target, model_.blendWeight());
    }
    content = probe.publish(observations, prior, responses, information, request.request_id);
    role = "pcf";
  } else {
    role = sharedRole(options_.shared_variant);
    const std::string expected = role == "pcf" ? "register_pose" : (role == "cmr" ? "register_cmr" : "cache_prior");
    if (request.operation != expected) throw std::runtime_error("shared operation does not match capture role");
    content = probe.matched(observations, prior);
  }
  Json::Value values = content["responses"][role];
  Json::Value diagnostics = parseJsonText(values["diagnostics_json"].asString(), "shared diagnostics");
  const Json::Value shared = probe.diagnostics(content);
  for (const std::string &key : shared.getMemberNames()) diagnostics[key] = shared[key];
  diagnostics["registration_recomputed"] = probe.mode() == "collect";
  diagnostics["selected_target_source"] = role;
  diagnostics["solver_time_source"] = "shared_collection";
  values["request_id"] = request.request_id;
  values["operation"] = request.operation;
  values["run_id"] = request.run_id;
  values["model_id"] = request.model_id;
  values["base_frame_id"] = request.base_frame_id;
  values["diagnostics_json"] = canonicalJson(diagnostics);
  return values;
}

RegisterContactField::Response ContactFieldWorker::handle(const RegisterContactField::Request &request) {
  // Concurrent callbacks are rejected; a new registration invalidates the
  // previous observation cache even if this new registration later fails.
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  const double started = now();
  try {
    if (!lock.owns_lock()) throw std::runtime_error("worker busy; no solve started for this request");
    cache_.reset();
    validateIdentity(request, options_.base_frame);
    if (request.operation != "register_pose" && request.operation != "cache_prior" &&
        request.operation != "register_cmr") {
      throw std::runtime_error("unsupported registration operation");
    }
    const std::size_t count = request.observation_count;
    if (count < kMinObservations || count > kMaxObservations ||
        request.observations_row_major.size() != 16U * count) {
      throw std::runtime_error("observation_count/row-major length mismatch");
    }
    TransformVector observations(count);
    for (std::size_t i = 0; i < count; ++i) {
      observations[i] = Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(
          request.observations_row_major.data() + 16U * i);
    }
    const Eigen::Matrix4d prior = matrixFromRowMajor(request.prior_row_major);
    if (seen_registration_ids_.count(request.request_id)) {
      throw std::runtime_error("duplicate or stale registration request_id");
    }
    if (seen_registration_ids_.size() >= kMaxRequestIdentities) {
      throw std::runtime_error("request identity capacity reached; restart worker explicitly");
    }
    seen_registration_ids_.insert(request.request_id);

    Json::Value values;
    if (shared_probe_) {
      values = sharedValues(request, observations, prior);
      values["processing_seconds"] = now() - started;
    } else if (request.operation == "register_cmr") {
      throw std::runtime_error("CMR+RAC requires an explicit shared matrix bundle");
    } else if (request.operation == "register_pose") {
      values = processPcf(request, observations, prior);
    } else {
      // RAC-only: no registration; cache the observations for information at the visual prior.
      requireSe3(prior, "prior_base_target");
      const ObservationGate gate = validateObservations(observations);
      Json::Value diagnostics(Json::objectValue);
      diagnostics["registration_executed"] = false;
      diagnostics["information_at"] = "visual_prior";
      diagnostics["observations"] = static_cast<Json::UInt64>(count);
      diagnostics["distinct_exact_matrices"] = static_cast<Json::UInt64>(gate.distinct);
      diagnostics["translation_coverage_m"] = gate.translation_coverage;
      diagnostics["rotation_coverage_rad"] = gate.rotation_coverage;
      values["request_id"] = request.request_id;
      values["operation"] = request.operation;
      values["run_id"] = request.run_id;
      values["model_id"] = request.model_id;
      values["base_frame_id"] = request.base_frame_id;
      values["success"] = true;
      values["error"] = "";
      values["estimate_row_major"] = rowMajorJson(prior);
      values["solver_seconds"] = 0.0;
      values["processing_seconds"] = now() - started;
      values["observations"] = static_cast<Json::UInt64>(count);
      values["iterations"] = 0;
      values["solver_version"] = kPcfSolverVersion;
      values["registration_dof"] = 0;
      values["initial_guesses"] = 0;
      values["final_rank"] = 0;
      values["condition_is_finite"] = false;
      values["final_condition"] = 0.0;
      values["final_loss"] = 0.0;
      values["diagnostics_json"] = canonicalJson(diagnostics);
    }
    if (now() - started > options_.request_timeout_s) {
      throw std::runtime_error("registration exceeded full-chain request timeout; late result rejected");
    }
    for (const Eigen::Matrix4d &observation : observations) requireSe3(observation, "cached observations");
    auto cache = std::make_unique<Cache>();
    cache->registration_request_id = request.request_id;
    cache->token = randomToken();
    cache->run_id = request.run_id;
    cache->model_id = request.model_id;
    cache->base_frame_id = request.base_frame_id;
    cache->operation = request.operation;
    cache->observations = observations;
    cache->prior = prior;
    cache->selected_target = matrixFromJson(values["estimate_row_major"], "selected target");
    cache->chain_started = started;
    cache->created = now();
    RegisterContactField::Response response = responseFromJson(values);
    response.observation_token = cache->token;
    cache_ = std::move(cache);
    return response;
  } catch (const std::exception &error) {
    RegisterContactField::Response response;
    response.request_id = request.request_id;
    response.operation = request.operation;
    response.run_id = request.run_id;
    response.model_id = request.model_id;
    response.base_frame_id = request.base_frame_id;
    response.success = false;
    response.error = error.what();
    return response;
  }
}

EvaluateCaptureAnchor::Response ContactFieldWorker::handleAnchor(const EvaluateCaptureAnchor::Request &request) {
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  const double started = now();
  try {
    if (!lock.owns_lock()) throw std::runtime_error("worker busy; no information evaluation started");
    validateIdentity(request, options_.base_frame);
    if (!cache_) throw std::runtime_error("no live registration observation cache");
    const Cache &cache = *cache_;
    if (request.run_id != cache.run_id) throw std::runtime_error("cached registration identity mismatch: run_id");
    if (request.model_id != cache.model_id) throw std::runtime_error("cached registration identity mismatch: model_id");
    if (request.base_frame_id != cache.base_frame_id) {
      throw std::runtime_error("cached registration identity mismatch: base_frame_id");
    }
    if (request.registration_request_id != cache.registration_request_id) {
      throw std::runtime_error("cached registration identity mismatch: registration_request_id");
    }
    if (request.observation_token != cache.token) {
      throw std::runtime_error("observation_token mismatch; stale/different observations");
    }
    if (request.request_id == request.registration_request_id || seen_anchor_ids_.count(request.request_id)) {
      throw std::runtime_error("anchor request_id must be new and distinct from registration request_id");
    }
    if (now() - cache.created > options_.cache_ttl_s) {
      cache_.reset();
      throw std::runtime_error("registration observation cache expired");
    }
    if (now() - cache.chain_started > options_.request_timeout_s) {
      cache_.reset();
      throw std::runtime_error("Register-to-Evaluate full-chain timeout exceeded");
    }
    const Eigen::Matrix4d target = matrixFromRowMajor(request.applied_target_row_major);
    requireSe3(target, "applied target");
    if (cache.operation == "cache_prior" && target != cache.prior) {
      throw std::runtime_error("RAC-only information target must equal the unchanged visual prior");
    }
    seen_anchor_ids_.insert(request.request_id);

    Eigen::Matrix4d information_target = target;
    Matrix6d information;
    Json::Value support;
    Json::Value singular_values;
    int scaled_rank = 0;
    Json::Value shared_diagnostics(Json::objectValue);
    if (shared_probe_) {
      const Json::Value content = shared_probe_->matched(cache.observations, cache.prior);
      if ((target - cache.selected_target).cwiseAbs().maxCoeff() > 1e-12) {
        throw std::runtime_error("shared capture must use the frozen raw target without clipping");
      }
      const Json::Value &result = content["information"][sharedRole(options_.shared_variant)];
      information_target = matrixFromJson(result["estimate_B_F"], "estimate_B_F");
      information = informationFromJson(result["information_target6"]);
      support = result["support"];
      singular_values = result["diagnostic_scaled_singular_values"];
      scaled_rank = result["diagnostic_scaled_rank6"].asInt();
      shared_diagnostics = shared_probe_->diagnostics(content);
    } else {
      const Information info = extractInformation(model_, cache.observations, information_target);
      information = info.information;
      support = supportJson(info, model_.blendWeight());
      singular_values = flatJson(info.scaled_singular_values);
      scaled_rank = info.scaled_rank;
    }
    validateInformationMatrix(information);
    validateSupport(support, cache.observations.size());
    if (now() - cache.chain_started > options_.request_timeout_s) {
      cache_.reset();
      throw std::runtime_error("information completed after full-chain timeout; late result rejected");
    }
    Json::Value diagnostics(Json::objectValue);
    diagnostics["support"] = support;
    diagnostics["diagnostic_scaled_rank6"] = scaled_rank;
    diagnostics["diagnostic_scaled_singular_values"] = singular_values;
    diagnostics["observed_count"] = static_cast<Json::UInt64>(cache.observations.size());
    diagnostics["information_at"] = "exact_applied_target";
    diagnostics["all_observations_from_registration_cache"] = true;
    diagnostics["live_information_from_current_observations"] = !shared_probe_;
    diagnostics["shared_probe"] = shared_diagnostics;
    diagnostics["cache_age_s"] = now() - cache.created;
    diagnostics["full_chain_elapsed_s"] = now() - cache.chain_started;
    diagnostics["request_timeout_s"] = options_.request_timeout_s;
    diagnostics["cache_ttl_s"] = options_.cache_ttl_s;
    diagnostics["coordinate"] = kCoordinate;
    diagnostics["residual_unit"] = kResidualUnit;
    diagnostics["matrix_units"] = kMatrixUnits;
    diagnostics["frozen"] = kFrozen;
    diagnostics["covariance_interpretation"] = false;
    diagnostics["capture_stiffness_interpretation"] = false;
    diagnostics["target_truth_used"] = false;

    EvaluateCaptureAnchor::Response response;
    response.request_id = request.request_id;
    response.registration_request_id = request.registration_request_id;
    response.observation_token = request.observation_token;
    response.run_id = request.run_id;
    response.model_id = request.model_id;
    response.base_frame_id = request.base_frame_id;
    response.success = true;
    for (int i = 0; i < 16; ++i) {
      response.applied_target_row_major[static_cast<std::size_t>(i)] = target(i / 4, i % 4);
      response.information_target_row_major[static_cast<std::size_t>(i)] = information_target(i / 4, i % 4);
    }
    for (int i = 0; i < 36; ++i) response.information_target6_row_major[static_cast<std::size_t>(i)] = information(i / 6, i % 6);
    response.information_source = "applied_target";
    response.information_coordinates = kInformationCoordinates;
    response.information_units = kInformationUnits;
    response.observations = static_cast<std::uint32_t>(cache.observations.size());
    response.processing_seconds = now() - started;
    response.diagnostics_json = canonicalJson(diagnostics);
    cache_.reset();  // A successful anchor consumes this exact observation token.
    return response;
  } catch (const std::exception &error) {
    EvaluateCaptureAnchor::Response response;
    response.request_id = request.request_id;
    response.registration_request_id = request.registration_request_id;
    response.observation_token = request.observation_token;
    response.run_id = request.run_id;
    response.model_id = request.model_id;
    response.base_frame_id = request.base_frame_id;
    response.success = false;
    response.error = error.what();
    response.information_coordinates = kInformationCoordinates;
    response.information_units = kInformationUnits;
    return response;
  }
}

double verifyRuntimeManifoldCsv(const std::string &path, const ContactFieldModel &model) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("cannot read runtime manifold CSV " + path);
  std::string line;
  std::getline(stream, line);
  if (!line.empty() && line.back() == '\r') line.pop_back();
  const std::string axes = "xi_x,xi_y,xi_z,xi_rx,xi_ry,xi_rz";
  const bool indexed = line == "index," + axes;
  if (line != axes && !indexed) {
    throw std::runtime_error("Runtime manifold CSV must use the audited six xi/lambda columns");
  }
  double maximum = 0.0;
  std::size_t row = 0U;
  while (std::getline(stream, line)) {
    if (line.empty()) continue;
    if (row >= model.size()) throw std::runtime_error("Runtime manifold has more positions than the frozen model");
    std::istringstream fields(line);
    std::string field;
    std::vector<double> values;
    while (std::getline(fields, field, ',')) values.push_back(std::stod(field));
    if (values.size() != (indexed ? 7U : 6U)) throw std::runtime_error("Runtime manifold row has the wrong width");
    Vector6d xi;
    for (int axis = 0; axis < 6; ++axis) xi[axis] = values[(indexed ? 1U : 0U) + static_cast<std::size_t>(axis)];
    if (!xi.allFinite()) throw std::runtime_error("Runtime manifold has nonfinite values");
    const Eigen::Matrix4d transform = lie::expTransform(xi);
    requireSe3(transform, "runtime_manifold_csv");
    const double difference = (transform - model.transform(row)).cwiseAbs().maxCoeff();
    if (difference > 1e-12) {
      throw std::runtime_error("Runtime C++ manifold coordinates differ from the frozen model");
    }
    maximum = std::max(maximum, difference);
    ++row;
  }
  if (row != model.size()) throw std::runtime_error("Runtime manifold shape differs from the frozen model");
  return maximum;
}

} // namespace contact_field
} // namespace space_assembly_estimation
