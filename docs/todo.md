1. [ ] 自动化 FT sensor 多姿态标定，并确认补偿后的 contact wrench 可以稳定用于后续 benchmark 观测。
2. [x] 扩展笛卡尔轨迹规划流程：新增 planner command 入口和两段式 approach -> final trajectory。
3. [ ] 真机验证两段式 trajectory：先零增量，再 5-10 mm 小位移，确认 controller status 和 Foxglove 数据。
4. [ ] 控制器调参：基于 hold、单段 trajectory、两段 trajectory 分别记录误差、力矩和限幅状态。
5. [ ] 完成 benchmark：加入目标估计误差场景，评估无法完成对接时的接触力、位姿误差和停止条件。
6. [ ] 进一步开展 experiment：采集离线构性空间接触边界边界点云数据，构建流形，再做在线实验。
