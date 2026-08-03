#pragma once

// 真机接触流形采集所需的固定坐标变换。

#include <cstdint>
#include <string>

#include <Eigen/Core>
#include <ros/node_handle.h>

#include <space_assembly_common/geometry.h>

namespace space_assembly_runtime {
namespace contact_manifold {

/** attachment 控制坐标系到物理 male interface 的固定安装外参。 */
struct DockingInterfaceConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  std::string attachment_frame_id;
  std::string male_frame_id;
  Eigen::Matrix4d transform_attachment_male = Eigen::Matrix4d::Identity();
  bool translation_configured = false;

  bool complete() const noexcept { return translation_configured; }
};

/** 离线流形统一使用的规范化 female/male frame id。 */
struct OfflineContactManifoldConfig {
  std::string female_frame_id;
  std::string male_frame_id;
  double min_sample_force_norm = 0.0;
  double max_sample_force_norm = 0.0;
  std::uint64_t max_contact_samples = 0U;
};

/**
 * 读取 robot.yaml/docking_interface。
 * position_attachment_male 允许为空数组；此时配置可加载，但 complete() 为
 * false。
 */
bool loadDockingInterfaceConfig(const ros::NodeHandle &robot_config_root,
                                const std::string &expected_attachment_frame,
                                DockingInterfaceConfig *config,
                                std::string *detail);

/** 读取 experiment.yaml/offline_contact_manifold。 */
bool loadOfflineContactManifoldConfig(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_male_frame,
    OfflineContactManifoldConfig *config, std::string *detail);

/** 读取并校验 benchmark 中已批准的 attachment 对准位姿。 */
bool loadAlignedAttachmentPose(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_base_frame,
    const std::string &expected_attachment_frame,
    Eigen::Matrix4d *transform_base_aligned_attachment, std::string *detail);

/**
 * 读取 benchmark 的 Bxx 相机偏差，并返回它在 base 下对应的左乘变换。
 * requested_bias_id 为空时使用 benchmark/default_bias_id。
 */
bool loadBenchmarkBiasTransform(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_base_frame,
    const Eigen::Matrix4d &transform_base_aligned_attachment,
    const std::string &requested_bias_id, std::string *resolved_bias_id,
    Eigen::Matrix4d *transform_base_bias, std::string *detail);

/**
 * 由示教对准时的 attachment 位姿定义 female 位姿。
 * 对准状态固定为 ^F_M T*=I，因此
 * ^B_F T = ^B_A T* ^A_M T。
 */
Eigen::Matrix4d deriveBaseFemaleTransform(
    const Eigen::Matrix4d &transform_base_aligned_attachment,
    const Eigen::Matrix4d &transform_attachment_male);

/** 计算 lambda_FM=Log(^F_M T)，六维顺序为 [eta; xi]。 */
space_assembly_common::lie_group::Vector6d offlineMaleInFemaleCoordinates(
    const Eigen::Matrix4d &transform_base_attachment,
    const Eigen::Matrix4d &transform_base_female,
    const Eigen::Matrix4d &transform_attachment_male);

} // namespace contact_manifold
} // namespace space_assembly_runtime
