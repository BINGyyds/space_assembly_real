#pragma once

// 真机接触流形采集所需的固定坐标变换。

#include <string>

#include <Eigen/Core>
#include <ros/node_handle.h>

#include <space_assembly_common/geometry.h>

namespace space_assembly_runtime {
namespace contact_manifold {

/** attachment 控制坐标系到物理 peg 接口坐标系的固定安装外参。 */
struct DockingInterfaceConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  std::string attachment_frame_id;
  std::string peg_frame_id;
  Eigen::Matrix4d transform_attachment_peg = Eigen::Matrix4d::Identity();
  bool translation_configured = false;

  bool complete() const noexcept { return translation_configured; }
};

/** 离线流形统一使用的物理 hole/peg 坐标约定。 */
struct OfflineContactManifoldConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  std::string hole_frame_id;
  std::string peg_frame_id;
  Eigen::Matrix4d transform_hole_peg_aligned = Eigen::Matrix4d::Identity();
};

/**
 * 读取 robot.yaml/docking_interface。
 * position_attachment_peg 允许为空数组；此时配置可加载，但 complete() 为
 * false。
 */
bool loadDockingInterfaceConfig(const ros::NodeHandle &robot_config_root,
                                const std::string &expected_attachment_frame,
                                DockingInterfaceConfig *config,
                                std::string *detail);

/** 读取 experiment.yaml/offline_contact_manifold。 */
bool loadOfflineContactManifoldConfig(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_peg_frame, OfflineContactManifoldConfig *config,
    std::string *detail);

/** 读取并校验 benchmark 中以 attachment 为子坐标系的真实对准目标。 */
bool loadApprovedAttachmentTarget(
    const ros::NodeHandle &experiment_config_root,
    const std::string &expected_base_frame,
    const std::string &expected_attachment_frame,
    Eigen::Matrix4d *transform_base_attachment_target, std::string *detail);

/**
 * 由对准时 attachment 目标恢复物理 hole 位姿：
 * O_T_H = O_T_attachment* attachment_T_P inverse(H_T_P*)。
 */
Eigen::Matrix4d
deriveBaseHoleTransform(const Eigen::Matrix4d &transform_base_attachment_target,
                        const Eigen::Matrix4d &transform_attachment_peg,
                        const Eigen::Matrix4d &transform_hole_peg_aligned);

/** 将实际 attachment FK 位姿转换成仿真兼容的 Log(H_T_P)。 */
space_assembly_common::lie_group::Vector6d
offlineCoordinates(const Eigen::Matrix4d &transform_base_attachment,
                   const Eigen::Matrix4d &transform_base_hole,
                   const Eigen::Matrix4d &transform_attachment_peg);

} // namespace contact_manifold
} // namespace space_assembly_runtime
