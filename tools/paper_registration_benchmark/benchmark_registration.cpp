// Benchmark wrapper only. Solver sources are an unchanged archive of the
// current hardware repository. No scoring truth or old estimates are read.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <dirent.h>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sched.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <time.h>
#include <vector>
#include <Eigen/LU>
#include <json/json.h>
#include "space_assembly_estimation/contact_field_registration.h"
#include "space_assembly_estimation/npz_reader.h"
#include "space_assembly_estimation/symmetric_cmr.h"

namespace cf = space_assembly_estimation::contact_field;
namespace npz = space_assembly_estimation::npz;
using Samples = space_assembly_estimation::TransformVector;
using Clock = std::chrono::steady_clock;
using Ticks = std::map<int, std::pair<double, double>>;

void require(bool value, const std::string &message) {
  if (!value) throw std::runtime_error(message);
}
Json::Value matrixJson(const Eigen::Matrix4d &matrix) {
  Json::Value values(Json::arrayValue);
  for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) values.append(matrix(r, c));
  return values;
}
void writeJson(const std::string &path, const Json::Value &value) {
  std::ofstream stream(path);
  stream << value << '\n';
  require(stream.good(), "Cannot write output");
}
double processSeconds() {
  timespec value{};
  require(clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &value) == 0, "CPU clock unavailable");
  return value.tv_sec + value.tv_nsec * 1e-9;
}
int threadCount() {
  DIR *directory = opendir("/proc/self/task");
  require(directory != nullptr, "Cannot read process threads");
  int count = 0;
  while (auto *entry = readdir(directory)) if (entry->d_name[0] != '.') ++count;
  closedir(directory);
  return count;
}
Ticks ticks() {
  std::ifstream stream("/proc/stat");
  std::string line;
  Ticks result;
  while (std::getline(stream, line)) {
    std::istringstream row(line);
    std::string name;
    row >> name;
    if (name.size() <= 3 || name.substr(0, 3) != "cpu") continue;
    double total = 0, idle = 0;
    for (int i = 0; i < 8; ++i) {
      double value;
      row >> value;
      total += value;
      if (i == 3 || i == 4) idle += value;
    }
    result[std::stoi(name.substr(3))] = {total, idle};
  }
  return result;
}
std::map<int, double> utilization(const Ticks &before, const Ticks &after) {
  std::map<int, double> result;
  for (const auto &entry : before) {
    const auto end = after.at(entry.first);
    const double elapsed = end.first - entry.second.first;
    result[entry.first] = elapsed > 0 ? 1 - (end.second - entry.second.second) / elapsed : 0;
  }
  return result;
}

int main(int argc, char **argv) {
  if (argc != 5) {
    std::cerr << "usage: benchmark_registration MODEL_ROOT INPUTS_NPZ PLAN_JSON OUTPUT_JSON\n";
    return 2;
  }
  Json::Value output;
  output["status"] = "running";
  output["records"] = Json::Value(Json::arrayValue);
  try {
    Json::Value plan;
    std::ifstream(argv[3]) >> plan;
    const int cpu = plan["cpu"].asInt();
    const int sibling = plan["sibling"].asInt();
    const bool formal = plan["formal"].asBool();
    const int repeats = plan["repeats"].asInt();
    cpu_set_t mask;
    CPU_ZERO(&mask);
    CPU_SET(cpu, &mask);
    require(sched_setaffinity(0, sizeof(mask), &mask) == 0, "CPU affinity failed");
    Eigen::setNbThreads(1);
    output["plan"] = plan;
    output["eigen_threads"] = Eigen::nbThreads();
    output["compiler"] = __VERSION__;
    output["eigen_version"] = std::to_string(EIGEN_WORLD_VERSION) + "." +
      std::to_string(EIGEN_MAJOR_VERSION) + "." + std::to_string(EIGEN_MINOR_VERSION);
    output["pcf_solver_version"] = cf::kPcfSolverVersion;
    output["cmr_solver_version"] = cf::kCmrSolverVersion;
    const auto model = cf::ContactFieldModel::load(argv[1]);
    const cf::SymmetricCmr cmr(model);
    output["model_id"] = model.modelId();
    output["offline_points"] = Json::UInt64(model.size());
    require(model.size() == 19843, "Expected the current hardware lotus model");
    const auto inputs = npz::load(argv[2]);
    const auto observations = inputs.at("observations").doubles();
    const auto offsets = inputs.at("offsets").integers();
    const auto priors = inputs.at("prior").doubles();
    require(offsets.size() == 61 && priors.size() == 60 * 16, "Expected 60 frozen hardware inputs");
    std::vector<Samples> samples(60);
    Samples initial;
    for (std::size_t i = 0; i < 60; ++i) {
      for (auto j = offsets[i]; j < offsets[i + 1]; ++j)
        samples[i].push_back(Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(
          observations.data() + 16 * static_cast<std::size_t>(j)));
      initial.push_back(Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(priors.data() + 16 * i));
      cf::validateObservations(samples[i], .005, 2 * std::acos(-1.0) / 180);
    }
    if (formal) {
      bool idle = false;
      for (int attempt = 0; attempt < 60; ++attempt) {
        const auto before = ticks();
        std::this_thread::sleep_for(std::chrono::seconds(2));
        const auto busy = utilization(before, ticks());
        double total = 0;
        for (const auto &entry : busy) total += entry.second;
        if (total < 1.0 && busy.at(cpu) < .1 && busy.at(sibling) < .1) {
          output["initial_busy_cores"] = total;
          idle = true;
          break;
        }
        std::cerr << "Waiting for idle CPU " << attempt + 1 << "/60\n";
      }
      require(idle, "CPU did not become idle");
      output["cpu_idle_confirmed"] = true;
    }
    const std::string controls = plan["controls_root"].asString();
    std::map<std::string, std::unique_ptr<cf::ContactFieldModel>> fields;
    for (const auto &name : {"poses_only", "pca_matched", "zero_gradient"})
      fields[name] = std::make_unique<cf::ContactFieldModel>(cf::ContactFieldModel::load(controls + "/" + name));
    const auto start_archive = npz::load(controls + "/starts.npz");
    const auto start_values = npz::require(start_archive, "starts", {60U, 8U, 4U, 4U}).doubles();
    std::vector<Samples> starts(60);
    for (std::size_t i = 0; i < 60; ++i) for (std::size_t j = 0; j < 8; ++j)
      starts[i].push_back(Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(
          start_values.data() + 16 * (8*i+j)));
    struct Result {
      Eigen::Matrix4d estimate = Eigen::Matrix4d::Identity();
      std::size_t iterations = 0;
      Json::Value per_start = Json::Value(Json::arrayValue);
      Json::Value alternative;
    };
    const auto solve = [&](const std::string &method, int index) {
      Result output;
      if (method == "symmetric_cmr_nearest_group") {
        const auto result = cmr.solve(samples[index], initial[index]);
        output.estimate = result.estimate_base_target;
        output.iterations = result.history.size();
      } else if (method == "pcf" || fields.count(method)) {
        const auto result = cf::estimatePcf(method == "pcf" ? model : *fields.at(method), samples[index], initial[index]);
        output.estimate = result.estimate_base_target;
        output.iterations = result.history.size();
      } else {
        require(method == "pcf_min_cost" || method == "cmr_mean" || method == "cmr_min_cost", "Unknown method");
        Samples estimates;
        std::vector<double> costs;
        for (int j = 0; j < 8; ++j) {
          Eigen::Matrix4d estimate;
          double cost = 0;
          std::size_t iterations;
          const auto started = Clock::now();
          if (method == "pcf_min_cost") {
            const auto result = cf::estimatePcf(model, samples[index], starts[index][j]);
            estimate = result.estimate_base_target;
            cost = result.history.back().loss;
            iterations = result.history.size();
          } else {
            const auto result = cmr.solve(samples[index], starts[index][j]);
            estimate = result.estimate_base_target;
            iterations = result.history.size();
          }
          const double elapsed = std::chrono::duration<double>(Clock::now() - started).count();
          if (method == "cmr_min_cost" || (method == "cmr_mean" && !formal))
            cost = cmr.cost(samples[index], estimate);
          costs.push_back(cost);
          estimates.push_back(estimate);
          output.iterations += iterations;
          Json::Value record;
          record["start"] = j;
          record["estimate_row_major"] = matrixJson(estimate);
          record["cost"] = cost;
          record["iterations"] = Json::UInt64(iterations);
          record["solver_seconds"] = elapsed;
          output.per_start.append(record);
        }
        const auto best = static_cast<std::size_t>(std::min_element(costs.begin(), costs.end()) - costs.begin());
        output.estimate = method == "cmr_mean" ? cf::cmrGroupMean(estimates) : estimates[best];
        if (method == "cmr_mean" && !formal) output.alternative = matrixJson(estimates[best]);
      }
      return output;
    };
    std::vector<std::string> methods;
    for (const auto &name : plan["methods"]) methods.push_back(name.asString());
    require(methods.size() >= 2 && methods[0] == "symmetric_cmr_nearest_group" && methods[1] == "pcf",
            "First two methods must be the alternating single-start pair");
    // One complete untimed solve per method, on round01/B01.
    for (const auto &method : methods) solve(method, 0);
    require(threadCount() == 1, "Expected a single-threaded process");
    output["process_threads_after_warmup"] = threadCount();
    output["load_windows"] = Json::Value(Json::arrayValue);
    double window_wall = 0, window_cpu = 0, window_other = 0;
    int window_calls = 0;
    const auto finish_window = [&](bool enforce) {
      if (window_wall == 0) return;
      Json::Value row;
      row["measured_seconds"] = window_wall;
      row["calls"] = window_calls;
      row["cpu_to_wall_ratio"] = window_cpu / window_wall;
      row["other_busy_cores"] = window_other / window_wall;
      row["enforced"] = enforce;
      output["load_windows"].append(row);
      if (enforce) {
        require(window_cpu / window_wall >= .95, "Sustained CPU scheduling interference");
        require(window_other / window_wall < 1.0, "Sustained concurrent CPU workload");
      }
      window_wall = window_cpu = window_other = 0;
      window_calls = 0;
    };
    int input_order = 0;
    for (const auto &selected : plan["indices"]) {
      const int index = selected.asInt();
      require(index >= 0 && index < 60, "Bad input index");
      for (int repeat = 0; repeat < repeats; ++repeat) {
        auto order_methods = methods;
        if ((input_order + repeat) % 2) std::swap(order_methods[0], order_methods[1]);
        if (methods.size() > 2) std::rotate(order_methods.begin()+2,
          order_methods.begin()+2+(input_order+repeat)%(methods.size()-2), order_methods.end());
        for (std::size_t order = 0; order < order_methods.size(); ++order) {
          const auto &method = order_methods[order];
          const auto before = ticks();
          const double cpu_start = processSeconds();
          const auto start = Clock::now();
          const auto result = solve(method, index);
          const double seconds = std::chrono::duration<double>(Clock::now() - start).count();
          const auto &estimate = result.estimate;
          const double cpu_seconds = processSeconds() - cpu_start;
          const auto busy = utilization(before, ticks());
          double other_busy = 0;
          for (const auto &entry : busy) if (entry.first != cpu) other_busy += entry.second;
          Json::Value row;
          row["index"] = index;
          row["repeat"] = repeat + 1;
          row["method_order"] = Json::UInt64(order + 1);
          row["method"] = method;
          row["observations"] = Json::UInt64(samples[index].size());
          row["solver_seconds"] = seconds;
          row["iterations"] = Json::UInt64(result.iterations);
          row["estimate_row_major"] = matrixJson(estimate);
          row["per_start"] = result.per_start;
          if (!result.alternative.isNull()) row["cmr_min_cost_estimate"] = result.alternative;
          row["process_cpu_seconds"] = cpu_seconds;
          row["cpu_to_wall_ratio"] = cpu_seconds / seconds;
          row["other_busy_cores"] = other_busy;
          row["sibling_busy_fraction"] = busy.at(sibling);
          row["process_threads"] = threadCount();
          output["records"].append(row);
          writeJson(argv[4], output);
          require(estimate.allFinite(), "Nonfinite pose");
          const auto rotation = estimate.topLeftCorner<3, 3>();
          require((rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() < 1e-8 &&
                  std::abs(rotation.determinant() - 1) < 1e-8, "Invalid rotation");
          require(threadCount() == 1, "Extra numerical threads");
          if (formal) {
            // Assess sustained interference across at least five seconds of
            // measured calls; short desktop/SMT spikes remain diagnostic only.
            window_wall += seconds;
            window_cpu += cpu_seconds;
            window_other += other_busy * seconds;
            ++window_calls;
            if (window_wall >= 5.0) finish_window(true);
          }
        }
      }
      std::cerr << ++input_order << "/" << plan["indices"].size() << " input=" << index << '\n';
    }
    if (formal) finish_window(false);
    output["status"] = "completed";
    writeJson(argv[4], output);
    return 0;
  } catch (const std::exception &error) {
    output["status"] = "failed";
    output["error"] = error.what();
    writeJson(argv[4], output);
    std::cerr << error.what() << '\n';
    return 1;
  }
}
