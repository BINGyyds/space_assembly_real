# 一些比较重要的注释

## 仿真原始 site 坐标的对准变换

raw_aligned_h_T_p = inv(A_T_h) @ A_T_p
A_T_h = target/hole frame 在 base/world 下的位姿
A_T_p = peg/moving frame 在 base/world 下的位姿
raw_aligned_h_T_p:
  - [9.999998416e-01, -5.154937176e-04, -2.260183406e-04, -3.308040796e-05]
  - [5.155056887e-04, 9.999998657e-01, 5.291034746e-05, -9.262954255e-05]
  - [2.259910353e-04, -5.302685281e-05, 9.999999731e-01, 1.537412551e-03]
  - [0.0, 0.0, 0.0, 1.0]
raw_aligned_h_T_p = target_T_moving_final

离线流形统一采用“对准状态为单位阵”的规范坐标：

canonical_H_T_P = inv(raw_aligned_h_T_p) @ raw_H_T_P

真机直接用示教对准 pig 位姿定义 canonical hole，因此不需要测量物理 hole
位姿；仿真则在规划和写 CSV 时完成上述规范化。旧的 raw `Log(H_T_P)` 数据
需要先转换，不能与规范化后的真机数据直接混用。
