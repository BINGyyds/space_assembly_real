# on_orbit_services scripts

常驻运行节点：

- `on_orbit_supervisor.py`：运行时路由、模式切换、controller 选择、reference 转发

边界说明：

- 系统级参数入口由 `on_orbit_bringup/config/` 持有，例如 `supervisor.yaml`
- 实验与 demo 入口统一位于 `on_orbit_apps/scripts/`
