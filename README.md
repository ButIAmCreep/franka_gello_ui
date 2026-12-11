# 双臂冰淇淋遥操作与采集

本项目使用双 GELLO 遥操作双 Franka FR3，右侧使用 Franka Hand，采集三路相机和机械臂数据，保存为 ROS 2 MCAP。

## 启动

在设备连接、机械臂与操作环境准备好之后：

```bash
cd /home/litchi/Downloads/franka-data-collection
source /home/litchi/miniforge3/etc/profile.d/conda.sh
conda activate gello-upper-body-teleop
./ops/run/start_local_dual_collection.sh --supervised --data-root /home/litchi/franka_teleop_data
```

保持启动终端打开。界面支持为下一条采集选择可写目录。左踏板开始录制，右踏板结束录制；中踏板使双臂回到保存的起始位。录制结束后等待校验完成，并在界面选择质量评价。

## 起始位和退出

双臂使用同一组冰淇淋任务起始位置。界面的“记录当前位置为就绪位”会更新这组位置。回位动作会让机械臂运动，操作时请确认路径和工作区域。

结束采集后，先在界面停止跟随并完成录制，再关闭启动窗口或按 Ctrl-C，等待容器退出。异常时可用 `docker ps` 查看剩余容器。

## 主要目录

- `ops/run/start_local_dual_collection.sh`：采集和遥操作启动入口。
- `config/local_dual/`：本机设备、GELLO 标定和 Franka Hand 配置。
- `apps/operator_gui/`：操作界面。
- `teleop_runtime/local_dual/`：夹爪、脚踏板和状态桥接。
- `ros_ws/src/`：控制、相机、遥测和采集 ROS 包。
- `data_collection/`：采集配置和说明。

本机清理前的项目与回位配置备份保存在 `/home/litchi/Downloads/franka-data-collection-backup-20261210-175650/`。录制数据不在该项目备份中。
