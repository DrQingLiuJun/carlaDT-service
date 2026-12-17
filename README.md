# CARLA 数字孪生控制台

面向 CARLA 与 ROS 车队的数字孪生实验控制台。系统将 CARLA 虚拟车辆、动捕物理车辆、路线规划、同步跟踪、运行遥测和实验记录纳入同一工作流。

## 功能

- 实时 CARLA 场景编排、车道地图、起终点位姿、路线规划与运行控制。
- 多车虚实同步：Rcar1 对应 `ego`，Rcar2/Rcar3 对应 `obstacle-1`/`obstacle-2`，Rcar4 通过车辆注册接入；各车独立预检、启停和故障保护。
- ROS 车队状态、动捕位置、键盘驾驶、摄像头画面和车端控制器配置。
- 自动保存逐车运行遥测，提供轨迹、速度、控制量、跟踪误差图及 CSV、SVG、PDF、PNG 导出。
- 地图、场景、记录、录像和日志保存在 `runtime/`，不纳入代码版本。

## 环境

- Linux 主机、Python 3.10+、Node.js 和 npm。
- 与部署环境匹配的 CARLA 服务端和 Python 客户端。原生 CARLA 进程解释器可通过 `CARLADT_CARLA_PYTHON` 指定。
- 启用物理车或虚实同步时，需要 ROS 2 Humble 车端控制器及动捕/车队桥接服务。

## 安装与启动

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.lock
npm ci
npm run build
./start.sh
```

默认监听 `0.0.0.0:8765`。可通过 `CARLADT_HTTP_HOST`、`CARLADT_HTTP_PORT` 修改监听地址和端口。启动脚本会检查依赖；检测到控制台已运行时，会尝试重启以加载新代码。

CARLA 服务端根目录可用 `CARLADT_SERVER_ROOT` 指定。服务器本地的地图、动捕标定和车队地址按实际部署配置，不要提交到代码仓库。

车端参数下发需要显式设置 `CARLADT_CAR_USER` 和 `CARLADT_CAR_PASSWORD`。密码未配置时，下发操作会失败并返回配置提示；不要把凭据写进代码或提交到仓库。

## 验证

```bash
npm run build
.venv/bin/python -m pytest -q
```

## 目录

- `backend/`：API、CARLA 桥接、车队同步、规划、记录和图表导出。
- `frontend/`：React/Vite 控制台。
- `vehicle_agent/`：车辆资源与状态代理。
- `scripts/`：地图和媒体辅助工具。
- `native-fixes/`：CARLA 原生 RPC 安全关闭修复及验证工具。
- `runtime/`：运行时数据目录；由部署实例管理，不纳入 Git。

## 沙盘部署补充

- 车辆注册表 `scripts/enrolled_vehicles.json` 由现场配置生成。自动恢复使用服务器用户的 `~/.ssh/fleet_recover17` 和 `~/.ssh/fleet_hosts17`，车端需配置受限恢复命令。密钥和注册表不入库。
- 新车 WebRTC 部署依赖 `vehicle_agent/camera/rdk-x5-python310.tar.gz`（RDK X5、AArch64、Python 3.10）。从沙盘服务器同路径复制到新部署，SHA-256 为 `eae19a2280e065984e2fdd03cb2d76d75b9ca9139e27788fed6a64e744ecbcfc`。该第三方运行包不入库。
