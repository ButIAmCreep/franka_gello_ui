# 双臂 Franka GELLO 遥操作界面

当前桌面操作界面的源码，提供双臂遥操作、右侧 Franka Hand、采集状态、保存目录选择和人工数据评价等界面。界面通过本机 TCP 与遥操作后端和采集器通信。

## 运行界面

需要 Python 3.10 或更新版本及 PySide6：

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python apps/operator_gui/operator_gui.py --host 127.0.0.1 --port 5590 --collection-host 127.0.0.1 --collection-port 5592
```

本仓库只包含界面及其任务列表；机械臂控制、GELLO、Franka Hand 桥接、相机与 MCAP 采集器属于外部后端，不包含在此仓库中。启动界面不会自动启动这些后端，未连接时无法控制设备或采集数据。硬件使用需在已验证的本地项目和设备环境中运行。

数据采集与机器人控制依赖各自的运行环境、网络、设备权限和安全检查，具体以使用的后端配置为准。
