# Zerith H1 Pro

[English](README.md) | [简体中文](README_zh.md)

[查看机器人构型说明](description.md)

Zerith H1 Pro 的独立 Forge robot 交付包，包含真机 driver、Python 3.12 SDK runtime、基础 CLI，以及最小 Dora 真机/仿真 demo。

## 节点接口与接线

将 H1 Pro 机器人及相机接入 Dora。独立相机入口从相机配置读取输出端口名。

| 运行入口 | 输入 | 输出 | 常见上游类型 | 常见下游类型 |
| --- | --- | --- | --- | --- |
| `robots-zerith-h1-pro` | `tick`, `command`, `master_joint_state`, `locomotion_command`, `done` | `joint_state`, `image/high`, `image/left`, `image/right` | 控制器 / 遥操作 | 策略 / 显示节点 |
| `robots-zerith-h1-pro-camera` | `tick` | `camera.output_id`, `camera.depth_output_id` | 定时器 | 显示节点 / 策略 |

命令定义 · [pyproject.toml](pyproject.toml) (`robots-zerith-h1-pro`, `robots_zerith_h1_pro`, `robot_zerith_h1_pro`, `robots-zerith-h1-pro-camera`, `robots_zerith_h1_pro_camera`)

端口定义 · [camera_io.py](src/robots_zerith_h1_pro/camera_io.py) · [camera_main.py](src/robots_zerith_h1_pro/camera_main.py) · [main.py](src/robots_zerith_h1_pro/main.py) · [subprocess_node.py](src/robots_zerith_h1_pro/subprocess_node.py)

示例接线

- [examples/02_dora_tests/hardware_minimal/dataflow.yaml](examples/02_dora_tests/hardware_minimal/dataflow.yaml) — `task_robot/robot_0/action` → `zerith_h1_pro/command` · `zerith_h1_pro/joint_state` → `task_robot/robot_0/state`

### Endpoint 注册与 Tool 映射

本仓节点通过 Dora 端口接入，未注册 Forge ToolEndpoint。

### 版本适用范围

| 分支 | 运行环境 | 对应版本源码 |
| --- | --- | --- |
| `main` | Forge 2.x | [pyproject.toml](pyproject.toml) · [接口实现](src/robots_zerith_h1_pro/main.py) |
| `stable/1.x` | Forge 1.x | [pyproject.toml](https://github.com/PhyAgentOS/adapter-robot-zerith-h1-pro/blob/b3ae2265097ac2fce1375562cd3e97e8fd035c13/pyproject.toml) · [接口实现](https://github.com/PhyAgentOS/adapter-robot-zerith-h1-pro/blob/b3ae2265097ac2fce1375562cd3e97e8fd035c13/src/robots_zerith_h1_pro/main.py) |

## 版本与环境

本版本为 **2.1.0**，对应 Forge 2.x / Dora 1.x。**BREAKING CHANGE**：不能把本节点与 Forge 1.x / Dora 0.4.x 节点直接混用；调用方、消息生产者/消费者和 `adapter-forge-gateway` 必须对齐版本线。旧部署继续使用 `stable/1.x`。

- Python 3.12；冻结依赖为 Dora 1.0.1、Forge Common 2.1.0、Msgs 2.1.0、Robot 2.0.0、Pillow 13。
- Msgs 2.1.0 支持 Pillow 13，消除旧 Msgs/Pillow 上限冲突；构建使用修复版 setuptools。
- 厂商 SDK 为 Linux x86_64 / CPython 3.12 原生库。macOS 可以做部分软件测试，不能加载这些 `.so` 或代替 Linux 真机验收。相机独立入口同样受 SDK 平台限制。
- 使用 `uv sync --frozen`；PyInstaller 构建也使用 `uv.lock` 和公开包源，不再依赖相邻 Forge 源码目录或临时重新解析依赖。
- 已有仿真资产与节点入口保留。升级依赖不代表真机、持续运行或回滚验收通过；每个入口须分别执行 `dora run`，串联测试须包含同版本线的 `adapter-forge-gateway`。

## 快速检查

```bash
uv sync --frozen --python 3.12
uv run robots-zerith-h1-pro --help
uv run python -c "from zerith_h1_pro.driver import ZerithH1ProDriver"
```

真机配置从 `config/config.yaml` 或 `config/config.example.yaml` 开始修改。`sdk_root` 可省略：开发时默认使用本包 `third_party/H1_SDK_1.3.7`；PyInstaller 节点内置同版本 SDK。

`move-actuator` 是有意限制为 **LOW_LEVEL-only** 的真机安全命令；传入 `--control-mode gravity_compensation_level` 会在构造 driver 或加载 SDK 前直接拒绝，不会自动恢复或切换到 gravity compensation 模式。

源码按职责拆分：`config.py` 管公开配置与默认值，`actuators.py` 管执行器元数据/换算，`sdk.py` 与 `camera_io.py` 管惰性 SDK I/O，`ipc.py` 管纯 IPC 编解码，`workers.py` 管子进程 worker，`subprocess_node.py` 只管父进程 Dora 编排，状态与安全机仍完整保留在 `driver.py`。

### 生命周期位姿合同

`positions` 只接受 `initial` 和 `reset`。follower 连接初始化后移动到 `initial`；断开时先停止底盘 locomotion，确认停车后再通过 `move_to_reset_position()` 移动到 `reset`，最后释放控制。

### 夹爪方向合同

厂商 H1 SDK 1.3.7 示例定义 `MOTOR_LEFT_ARM_8` / `MOTOR_RIGHT_ARM_8` 的 `Position=0.0` 为张开、`Position=1.5` 为闭合。Forge 对外统一使用物理 opening：`0.08 m` 张开、`0.0 m` 闭合，因此 driver 会做反向线性换算：

| Forge opening | SDK Position | 状态 |
| ---: | ---: | --- |
| `0.08 m` | `0.0` | 张开 |
| `0.0 m` | `1.5` | 闭合 |

低层命令和状态继续使用厂商低层示例采用的 `setMotorControl_low` / `getMotorState`；反馈速度同步转换为米每秒并反向，使正速度始终表示 opening 增大。

### 移动底盘合同

通用 `JointCommand`/`JointState` 合同继续保留 `wheel_left`、`wheel_right` 两项 velocity actuator，加上 21 项 position actuator 共 23 项。节点同时接受标准 Forge `locomotion_command` 输入（`forge_msgs.LocomotionCommand`）：`vx` 为前向米每秒，`vy` 不受差速底盘支持并强制为 `0`，`wz` 为逆时针正方向弧度每秒。follower 只在实际 SDK 模式为 `LOW_LEVEL` 时动作，底盘只调用双轮 `setChassis_low`，不会使用厂商高层移动 API。

`vx/wz` 先按配置限速，再按差速模型换算轮速；混合命令超过轮速上限时按同一比例缩放左右轮以保持曲率。直接 wheel `JointCommand` 必须同时提供左右轮 velocity。两条入口共用 LOW_LEVEL wheel write、模式锁和 watchdog；非零命令必须以快于 `locomotion_command_timeout_seconds` 的频率持续刷新，显式零命令和 `disconnect()` 也会给双轮发送零速。

如果轮速写入失败或未收到确认，即使正在关闭节点，驱动仍会尝试让双轮停车并报告原始故障。无法确认双轮已停时，驱动抛出 `ChassisStopUnconfirmedError`，此时应执行现场物理急停流程。

```yaml
wheel_radius_m: 0.0835
wheel_track_width_m: 0.379
locomotion_max_vx_mps: 0.08
locomotion_max_wz_radps: 0.4
locomotion_max_wheel_speed_radps: 1.0
locomotion_command_timeout_seconds: 0.25
```

`locomotion_max_wheel_speed_radps` 是 locomotion 与直接 wheel 指令共用的实际限值，接受有限正数；`5.0` 只是默认值，不再作为固定封顶。底盘速度配置仍须满足轮径、轮距与轮速约束。提高软件限值不代表厂商额定能力。

轮径和轮距来自交付模型，真机启用前必须校验有效滚动半径、转向方向和打滑影响。vendored SDK 只把 wheel 字段称为 `Speed`，没有明确写出单位，也未声明示例使用的 `±1` 是硬件上限；当前按 wheel rad/s 换算，并把 `1.0` 作为项目保守安全上限，必须通过架空轮的 `Speed_Actual` 与位置导数实测确认。Dora 中应将 `LocomotionCommand` source 直接连接到 Zerith 节点的 `locomotion_command`；每轮控制开始时，工作进程先检查只保留最新底盘命令的独立队列。随后用最多一个控制周期读取关节命令，等待已开始的调用返回，再下发各关节最新的位置目标。位置保活不会重发轮速。IPC 接收时间计入 watchdog freshness，过期非零命令不会重新启动底盘。

## 软件验证

```bash
uv lock --check
uv sync --frozen --extra test --python 3.12
uv run --frozen pytest tests -q
uv build
uv export --frozen --no-dev --no-emit-project --format requirements-txt --output-file requirements-audit.txt
uvx --python 3.12 pip-audit --requirement requirements-audit.txt
```

CI 保留依赖审计，并检查冻结依赖下的现有机器人二进制构建与 `--help` 启动。相机命令仍是源码/安装包中的独立排障入口，本次不新增相机二进制交付。

## 打包 Dora 节点

```bash
./scripts/build_pyinstaller.sh
# 产物: dist/robots_zerith_h1_pro
dist/robots_zerith_h1_pro --help
```

## Dora Demo

- 真机最小 demo：`examples/02_dora_tests/hardware_minimal`
- 仿真最小 demo：`examples/03_workflows/simulation/mujoco_H1_PRO/dataflow.minimal_v2.yaml`

两个 demo 都使用 Forge runtime 提供的二进制节点，并让 image/state 先进入 `task_robot` 后再输出到 viewer 或下游节点。

真机最小 demo 对 Dora 只暴露一个 `zerith_h1_pro` 节点。当前 H1 robot SDK 与 camera SDK 同进程加载会触发 native `exit 139`，所以 `src/robots_zerith_h1_pro/main.py` 内部启动 robot/camera 两个 subprocess 隔离 SDK，由父进程统一输出 `joint_state` 和 image topic 到 `task_robot`。`src/robots_zerith_h1_pro/camera_main.py` 保留为相机单独排障入口，不作为默认 demo 链路。
# 零次方 Zerith H1_PRO（Forge 机器人交付包）

## 交付内容

| 内容 | 路径 |
|------|------|
| **MJCF + meshes** | `assets/mjcf/`，仿真入口为 `scene.xml`，主模型为 `H1_PRO.xml` |
| **URDF** | `assets/urdf`，可用可视化工具（`https://viewer.robotsfan.com/`）查看
| **GLB / 可视化资产** | `assets/glb/`，由资产流水线生成
| **仿真配置示例** | `examples/03_workflows/simulation/mujoco_H1_PRO/` |
| **配置与标定模板** | `config/` |

`forge_runtime` 当前未发现上游内置的 零次方 Zerith H1_PRO 专用 `mujoco_assets` 示例；本仓已在 `examples/03_workflows/simulation/mujoco_H1_PRO/` 提供仿真配置示例，其 `simulator.yaml` 的 `model_path` 指向本仓 `assets/mjcf/scene.xml`。

## 目录结构

| 路径 | 说明 |
|------|------|
| `assets/urdf/` | URDF (规范落盘) |
| `assets/mjcf/` | MJCF、mesh、`scene.xml`、模型图片等 |
| `assets/glb/` | Web / 可视化 GLB |
| `examples/01_sdk_tests/` | 直连厂商/底层驱动的最小测试（与 Forge 解耦） |
| `examples/02_dora_tests/` | Dora 节点与 Topic 集成测试 |
| `examples/03_workflows/` | 端到端 Forge workflow（仿真 / 真机 / 同构 / VR） |
| `src/` | Forge 规范机器人节点源码（见下方说明） |
| `scripts/` | MJCF 校验、Dora 节点打包 |
| `config/` | 端口、相机、关节顺序、VR 标定等 |

## 资产状态

零次方 Zerith H1_PRO 的 MJCF、mesh 与 GLB 已完成同步并落盘到本仓，后续仿真与交付以本仓 `assets/` 下内容为准：

- `assets/mjcf/`：MuJoCo 仿真入口，使用 `scene.xml`，`attach` 前缀为 `item_1/`
- `assets/glb/H1_PRO.glb`：Web / 可视化交付资产（pipeline 产物）
- `assets/urdf/`：URDF与mjcf对应，可直接可视化

零次方 Zerith H1_PRO 的 MJCF、mesh 与 GLB 已完成同步并落盘到本仓，后续仿真与交付以本仓 `assets/` 下内容为准；常规开发、CI 与仿真示例不再依赖外部资产仓库。

## 仿真接入流程

分步说明、与 `forge_runtime` 对接要点及复现命令见：

**`examples/03_workflows/simulation/SIMULATION_INTEGRATION.md`**

摘要：资产齐 → `verify_mjcf` → 对齐约定 → 运行本仓 **`examples/03_workflows/simulation/mujoco_H1_PRO/`**（`model_path` 指本仓 `scene.xml`，`prefix: item_1/`，25 个 actuator 与 `task_robot` 一致）→ 自动 sweep + 人工观察 smoke check → 与真机对表。检查记录见 `examples/03_workflows/simulation/JOINT_SWEEP_CHECKLIST.md`。

## `src/` 与 Forge 节点

Forge / H1_PRO 专用节点源码应放在 `src/`，打包、校验、资产生成等辅助命令放在 `scripts/`。当前仿真示例复用 `forge_runtime` 的通用 MuJoCo / TaskRobot 节点；若后续增加真机节点、H1_PRO 专用适配层或 submodule，请在 `src/README.md` 记录实现位置、版本与入口。

## 交付与验收（摘要）

当前交付覆盖仿真资产与 Forge/Dora 仿真 workflow。真机节点、VR/同构参数、实机方向/零位/限位复核属于后续阶段；完成后在 `config/`、`examples/03_workflows/` 或 MR 中登记路径与命令。

## 分版本发布

默认分支已升级至 Forge 2.x；Forge 1.x 从 `stable/1.x` 维护发布。


**发布规则（强制）：** 合并版本/锁文件修改 → 在已审查提交上创建 annotated 版本标签 → 从该标签精确构建 → 校验产物 → 发布。禁止使用移动分支、未打标签的提交构建 Release，禁止覆盖已发布标签。

| 维护线 | 源码 | 节点/包版本 | 运行时 |
| --- | --- | --- | --- |
| Forge 1.x | `stable/1.x` | `1.x`，标签 `v1.X.Y` | Forge 1.x / Dora 0.4.x |
| Forge 2.x | `main` | `2.x`，标签 `v2.X.Y` | Forge 2.x / Dora 1.x |

**旧版版本号统一：** `stable/1.x` 原为 0.x 的节点以 **1.0.0** 发布，保留 Forge 1.x / Dora 0.4.x 依赖与运行行为。已有 1.x 版本保留。节点/包主版本与 Forge 兼容线一致，不再接受 0.x 发布标签。


两条线均从 `main` 运行 **Build versioned release**。先将版本和锁文件修改通过 PR 合并至对应源码分支，再在已审查提交上创建未占用的 **annotated** 标签，标签必须匹配包元数据。禁止移动已有标签或复用已发布版本。工作流使用自身已审查的发布工具与精确标签源码，旧标签无需包含新发布脚本。

```bash
# 替换为已存在、已审查、未发布且与源码元数据一致的标签。
TAG=v1.X.Y
gh workflow run release.yml --ref main -f release_line=1.x -f tag="$TAG"
TAG=v2.X.Y
gh workflow run release.yml --ref main -f release_line=2.x -f tag="$TAG"
```

流水线校验标签类型、源码提交、分支归属、源码版本及锁定的 Forge/Dora 兼容性；构建源码归档及项目支持的 wheel/sdist，检查 Python 分发元数据与 SHA-256，并创建或附加至 **GitHub Release 草稿**。不覆盖已发布 Release 或产物；发布前检查全部构建结果与验收依据。该流程不发布节点包至 PyPI。

设置 `build_binaries=true` 复用已有 Ubuntu 20.04 二进制工作流，保留原架构、CLI 和归档校验。也可直接运行 `build-ubuntu20.yml`，传入 `ref`、`version`、`release_line`；`ref` 必须为 annotated 标签，不能为移动分支。仅在所有选定任务通过后附加二进制产物。

源码归档保留标签中的文件；外部 SDK/submodule、模型下载与现场配置仍是独立前置条件。依赖或 SDK 构建失败不能视为发布验收通过。构建成功不代表单节点或串联 `dora run`、真机、真实模型、长稳态或回滚验收通过；每条验收链必须包含相同兼容线的 `adapter-forge-gateway`。Forge 2.x 属于 **breaking change**，整个部署的 Forge 库、节点版本与 Dora 必须对齐；1.x 保留在维护分支。
