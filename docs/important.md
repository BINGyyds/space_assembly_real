# 一些比较重要的注释

本文档采用 [坐标系与符号约定](notation.md)。仿真仓库和历史数据仍使用
`hole/peg`、`H_T_P` 等旧名称时，按本文给出的兼容关系解释。

## 仿真原始 site 坐标的对准变换

仿真模型可以直接读取完全对准状态下的 female/male site 位姿：

```text
raw_aligned_transform_female_male
  = inverse(transform_base_female) * transform_base_male
```

即

$$
{}^{\mathrm F}_{\mathrm M}T_{\mathrm{raw}}^\star
=
\left({}^{\mathrm B}_{\mathrm F}T\right)^{-1}
{}^{\mathrm B}_{\mathrm M}T.
$$

现有仿真配置中的 `raw_aligned_h_T_p` 就是该变换：

```yaml
raw_aligned_h_T_p:
  - [9.999998416e-01, -5.154937176e-04, -2.260183406e-04, -3.308040796e-05]
  - [5.155056887e-04, 9.999998657e-01, 5.291034746e-05, -9.262954255e-05]
  - [2.259910353e-04, -5.302685281e-05, 9.999999731e-01, 1.537412551e-03]
  - [0.0, 0.0, 0.0, 1.0]
```

离线流形统一采用“对准状态为单位阵”的规范坐标：

```text
canonical_transform_female_male
  = inverse(raw_aligned_transform_female_male)
    * raw_transform_female_male
```

因此对准时恒有

$$
{}^{\mathrm F}_{\mathrm M}T^\star=I.
$$

真机直接用示教对准的 male frame（当前 frame id 为 `pig`）定义 canonical
female frame（当前 frame id 为 `hole`），因此不需要测量物理 female 接口的绝对
位姿；仿真则在规划和写 CSV 时完成上述规范化。旧的 raw `Log(H_T_P)` 数据需要
先转换，不能与规范化后的真机数据直接混用。
