#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>

#include <Eigen/Core>
#include <json/json.h>

#include <space_assembly_estimation/EvaluateCaptureAnchor.h>
#include <space_assembly_estimation/RegisterContactField.h>
#include <space_assembly_estimation/contact_field_model.h>
#include <space_assembly_estimation/contact_field_registration.h>
#include <space_assembly_estimation/symmetric_cmr.h>

namespace space_assembly_estimation {
namespace contact_field {

inline constexpr const char *kInformationCoordinates = "target_local_right_x_y_z_rx_ry_rz";
inline constexpr const char *kInformationUnits = "standardized_height_squared_per_m_rad_outer_product";

struct WorkerOptions {
  std::string base_frame;
  double request_timeout_s = 30.0;
  double cache_ttl_s = 60.0;
  // Shared target-matrix probe: mode "" (off), "collect" or "reuse".
  std::string shared_mode;
  std::string shared_variant;
  std::string shared_probe_path;
  std::string shared_block_id;
  std::string bias_id;
  Json::Value configuration;  // active experiment/control/robot/controller parameters
  std::function<double()> clock;  // seconds; steady clock when empty
};

class SharedProbe;

// Pose-only frozen K60 registration and applied-target information services.
// Register returns an unlimited raw estimate; Evaluate uses the exact cached
// observations at the target the C++ task actually applies.
class ContactFieldWorker {
public:
  ContactFieldWorker(const ContactFieldModel &model, WorkerOptions options);
  ~ContactFieldWorker();

  RegisterContactField::Response handle(const RegisterContactField::Request &request);
  EvaluateCaptureAnchor::Response handleAnchor(const EvaluateCaptureAnchor::Request &request);

private:
  struct Cache;

  double now() const;
  Json::Value processPcf(const RegisterContactField::Request &request, const TransformVector &observations,
                         const Eigen::Matrix4d &prior) const;
  Json::Value sharedValues(const RegisterContactField::Request &request, const TransformVector &observations,
                           const Eigen::Matrix4d &prior);

  const ContactFieldModel &model_;
  WorkerOptions options_;
  std::unique_ptr<SymmetricCmr> cmr_;
  std::unique_ptr<SharedProbe> shared_probe_;
  std::unique_ptr<Cache> cache_;
  std::set<std::string> seen_registration_ids_;
  std::set<std::string> seen_anchor_ids_;
  std::mutex mutex_;
};

// Checks the C++ task's runtime manifold CSV against every frozen model pose;
// returns the largest matrix-entry difference.
double verifyRuntimeManifoldCsv(const std::string &path, const ContactFieldModel &model);

// Compact JSON with sorted keys; equal values give equal text and digest.
std::string canonicalJson(const Json::Value &value);

} // namespace contact_field
} // namespace space_assembly_estimation
