#pragma once
#include <space_assembly_estimation/capture_anchor_binding.h>
#include <string>
#include <stdexcept>
#include <cmath>
#include <cstddef>

namespace capture_research {
struct AnchorPayload {
  Eigen::Matrix<double,6,6> information_target6 = Eigen::Matrix<double,6,6>::Zero();
  Eigen::Matrix4d applied_target = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d information_target = Eigen::Matrix4d::Identity();
  std::string information_source;
  std::string anchor_id;
  std::string diagnostics_json;
  double processing_seconds = 0.;
};

// Pure contract verification; generated ROS messages are only structural inputs.
// No robot state, taught target, logging path, or command publisher is accepted.
template<class Request, class Response>
AnchorPayload validateAnchorResponse(const Request &request, const Response &response,
                                     std::size_t observation_count, bool paired = false) {
  if (!response.success) throw std::runtime_error("capture anchor rejected: " + response.error);
  if (request.observation_token.empty() || request.registration_request_id.empty() ||
      request.request_id != request.registration_request_id + "/anchor" ||
      response.request_id != request.request_id ||
      response.registration_request_id != request.registration_request_id ||
      response.observation_token != request.observation_token ||
      response.run_id != request.run_id || response.model_id != request.model_id ||
      response.base_frame_id != request.base_frame_id) {
    throw std::runtime_error("capture anchor identity/frame/token mismatch");
  }
  if (response.information_coordinates != "target_local_right_x_y_z_rx_ry_rz" ||
      response.information_units != "standardized_height_squared_per_m_rad_outer_product" ||
      response.observations != observation_count || observation_count < 100U ||
      !std::isfinite(response.processing_seconds) || response.processing_seconds < 0. ||
      response.applied_target_row_major.size() != 16U ||
      response.information_target6_row_major.size() != 36U) {
    throw std::runtime_error("capture anchor coordinates/units/diagnostics mismatch");
  }
  if (response.information_source != (paired ? "paired_first_shadow_pcf" : "applied_target") ||
      response.information_target_row_major.size() != 16U) {
    throw std::runtime_error("capture information provenance mismatch");
  }
  AnchorPayload out;
  for (std::size_t i=0; i<16U; ++i) {
    if (!std::isfinite(response.applied_target_row_major[i]) ||
        !std::isfinite(request.applied_target_row_major[i]) ||
        response.applied_target_row_major[i] != request.applied_target_row_major[i]) {
      throw std::runtime_error("capture anchor is not evaluated at the supplied applied target");
    }
    out.applied_target(i/4U,i%4U)=response.applied_target_row_major[i];
    if (!std::isfinite(response.information_target_row_major[i]) ||
        (!paired && response.information_target_row_major[i] != request.applied_target_row_major[i])) {
      throw std::runtime_error("capture information evaluation target mismatch");
    }
    out.information_target(i/4U,i%4U)=response.information_target_row_major[i];
  }
  for (std::size_t i=0; i<36U; ++i)
    out.information_target6(i/6U,i%6U)=response.information_target6_row_major[i];
  if (!out.information_target6.allFinite()) throw std::runtime_error("nonfinite capture information");
  // bindCaptureAnchor separately validates symmetry, PSD and geometry before use.
  out.information_source=response.information_source;
  out.anchor_id=request.request_id;
  out.processing_seconds=response.processing_seconds;
  out.diagnostics_json=response.diagnostics_json;
  return out;
}
} // namespace capture_research
