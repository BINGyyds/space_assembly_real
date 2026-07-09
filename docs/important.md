# 一些比较重要的注释

## 仿真当中构型空间接触流形的固定偏置
aligned_h_T_p = inv(A_T_h) @ A_T_p
A_T_h = target/hole frame 在 base/world 下的位姿
A_T_p = peg/moving frame 在 base/world 下的位姿
aligned_h_T_p:
  - [9.999998416e-01, -5.154937176e-04, -2.260183406e-04, -3.308040796e-05]
  - [5.155056887e-04, 9.999998657e-01, 5.291034746e-05, -9.262954255e-05]
  - [2.259910353e-04, -5.302685281e-05, 9.999999731e-01, 1.537412551e-03]
  - [0.0, 0.0, 0.0, 1.0]
aligned_h_T_p = target_T_moving_final

