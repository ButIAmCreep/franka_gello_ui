# Operations

- `run/`：标准遥操、仅双臂、Wuji、手动 UI、MoveIt 等运行入口。Harvest
  采集入口 `start_recording.sh` / `convert_recording.sh` 是独立只读进程，
  不替代 `start_wuji_teleop.sh`。
- `setup/`：Conda、本地包、Docker/ROS workspace 和 GELLO 驱动安装。
- `diagnostics/`：只读检查或显式诊断工具；可能移动硬件的工具会在自身文档中
  标明。

Local dual FR3 + GELLO + right Franka Hand entry points are documented in
`diagnostics/local_dual/README.md`. They are restricted to `fr3_sharpa`; the
right arm gate follows the operator-authorized mirrored GELLO mapping, while
the independently unverified Franka Hand input remains blocked.

所有脚本都从自身位置解析仓库根目录，可以从任意当前工作目录调用。
