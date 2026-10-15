// Offline replay of frozen pose-only inputs through the C++ contact-field
// backend (PCF, symmetric CMR and information at the PCF estimate).
//
//   contact_field_replay MODEL_ROOT INPUTS_NPZ OUTPUT_JSON [first count]
//
// INPUTS_NPZ uses the Data release schema: observations (N,4,4), offsets
// (R+1), prior (R,4,4). No scoring truth is read.

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>

#include <json/json.h>

#include "space_assembly_estimation/contact_field_model.h"
#include "space_assembly_estimation/contact_field_registration.h"
#include "space_assembly_estimation/npz_reader.h"
#include "space_assembly_estimation/symmetric_cmr.h"

namespace cf = space_assembly_estimation::contact_field;
namespace npz = space_assembly_estimation::npz;

namespace {

Json::Value matrixJson(const Eigen::MatrixXd &matrix) {
  Json::Value values(Json::arrayValue);
  for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
    for (Eigen::Index column = 0; column < matrix.cols(); ++column) values.append(matrix(row, column));
  }
  return values;
}

double secondsSince(const std::chrono::steady_clock::time_point &start) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

} // namespace

int main(int argc, char **argv) {
  if (argc != 4 && argc != 6) {
    std::cerr << "usage: contact_field_replay MODEL_ROOT INPUTS_NPZ OUTPUT_JSON [first count]\n";
    return 2;
  }
  try {
    auto started = std::chrono::steady_clock::now();
    const cf::ContactFieldModel model = cf::ContactFieldModel::load(argv[1]);
    const double load_seconds = secondsSince(started);
    started = std::chrono::steady_clock::now();
    const cf::SymmetricCmr cmr(model);
    const double cmr_setup_seconds = secondsSince(started);

    const npz::Archive inputs = npz::load(argv[2]);
    const std::vector<double> observations = inputs.at("observations").doubles();
    const std::vector<std::int64_t> offsets = inputs.at("offsets").integers();
    const std::vector<double> priors = inputs.at("prior").doubles();
    const std::size_t runs = offsets.size() - 1U;
    const std::size_t first = argc == 6 ? std::stoul(argv[4]) : 0U;
    const std::size_t count = argc == 6 ? std::stoul(argv[5]) : runs;

    Json::Value output;
    output["model_load_seconds"] = load_seconds;
    output["cmr_setup_seconds"] = cmr_setup_seconds;
    output["runs"] = Json::Value(Json::arrayValue);
    for (std::size_t run = first; run < std::min(runs, first + count); ++run) {
      space_assembly_estimation::TransformVector samples;
      for (std::int64_t i = offsets[run]; i < offsets[run + 1U]; ++i) {
        samples.push_back(Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(
            observations.data() + 16U * static_cast<std::size_t>(i)));
      }
      const Eigen::Matrix4d prior = Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(
          priors.data() + 16U * run);
      Json::Value record;
      record["index"] = static_cast<Json::UInt64>(run);
      // Replay reports the coverage; the minimum is applied online per interface.
      const cf::ObservationGate gate = cf::validateObservations(samples, 0.0, 0.0);
      record["distinct"] = static_cast<Json::UInt64>(gate.distinct);
      record["coverage"].append(gate.translation_coverage);
      record["coverage"].append(gate.rotation_coverage);

      started = std::chrono::steady_clock::now();
      const cf::PcfResult pcf = cf::estimatePcf(model, samples, prior);
      record["t_pcf"] = secondsSince(started);
      record["pcf"] = matrixJson(pcf.estimate_base_target);
      record["pcf_iterations"] = static_cast<Json::UInt64>(pcf.history.size());
      record["pcf_loss"] = pcf.history.back().loss;
      record["pcf_rank"] = pcf.history.back().rank;

      started = std::chrono::steady_clock::now();
      const cf::CmrResult symmetric = cmr.solve(samples, prior);
      record["t_cmr"] = secondsSince(started);
      record["cmr"] = matrixJson(symmetric.estimate_base_target);
      record["cmr_iterations"] = static_cast<Json::UInt64>(symmetric.history.size());

      const cf::Information info = cf::extractInformation(model, samples, pcf.estimate_base_target);
      record["info"] = matrixJson(info.information);
      record["info_singular"] = matrixJson(info.scaled_singular_values);
      record["info_rank"] = info.scaled_rank;
      output["runs"].append(record);
      std::cerr << "run " << run << ": pcf " << pcf.history.size() << " it " << record["t_pcf"].asDouble()
                << " s, cmr " << symmetric.history.size() << " it " << record["t_cmr"].asDouble() << " s\n";
    }
    std::ofstream(argv[3]) << output;
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "contact_field_replay: " << error.what() << '\n';
    return 1;
  }
}
