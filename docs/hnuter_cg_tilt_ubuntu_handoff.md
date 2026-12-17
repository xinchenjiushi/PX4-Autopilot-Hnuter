# Hnuter 重心与一级倾转零位 · Ubuntu 编译交接

2026-12-14 ｜ CUAV 7 Nano ｜ PX4 / NuttX ｜ 私有分支 [hnuter-cg-tilt](https://github.com/xinchenjiushi/PX4-Autopilot-Hnuter/tree/hnuter-cg-tilt)

**本次任务是在 Ubuntu 上编译并核验 CUAV 7 Nano 固件。** 请回传 `.px4` 文件、SHA-256、完整 Git 提交号和构建日志。实机刷写、参数标定和飞行验证另行安排。

| 交接项 | 当前状态 |
|---|---|
| 实机基线 | 第 53 号日志，`f8a3ad8ad46cd7dbed037b53e4d9d6d3b713a7fc` |
| 功能提交 | [67b89d78](https://github.com/xinchenjiushi/PX4-Autopilot-Hnuter/commit/67b89d78cf8bc74aedd1a203dbf9829beb96eeb5)，共修改 5 个源码文件 |
| 构建目标 | `cuav_7-nano_default`，板号 `7000`，镜像上限 1,966,080 字节 |
| 已验证 | PX4 参数生成、两个 C++ 模块的 POSIX 目标文件编译、离线计算测试 |
| 待验证 | NuttX 整板编译与链接、固件包校验、无桨台架及实机表现 |

## 1. 获取正确的代码

使用有私有仓库读取权限的 GitHub 账号。以下命令在 Ubuntu 的 Bash 中执行。仓库默认分支是 `hnuter-lqri`，请显式指定实验分支。首次使用独立目录，保留已有开发目录。

```bash
cd "$HOME"
git clone --single-branch --branch hnuter-cg-tilt \
  https://github.com/xinchenjiushi/PX4-Autopilot-Hnuter.git PX4-Hnuter-cg-tilt
cd "$HOME/PX4-Hnuter-cg-tilt"
```

已有该独立目录时，进入目录并运行 `git status -sb`。确认工作区干净且分支为 `hnuter-cg-tilt` 后，用 `git pull --ff-only origin hnuter-cg-tilt` 同步。若有本地改动，另选目录克隆。

```bash
git status -sb
git log -1 --oneline
git diff --stat 67b89d78..HEAD -- src boards ROMFS platforms
```

本交接文档的提交晚于功能提交。上面最后一条命令预期无输出。如有源码差异，先核对变化。需要严格复现原功能提交时，可在干净的独立目录执行 `git switch --detach 67b89d78`。记录构建时实际的 `HEAD`。

## 2. 配置环境并编译

仓库的 [Ubuntu 安装脚本](../Tools/setup/ubuntu.sh) 面向 Ubuntu 22.04 / 24.04。优先使用 x86_64 主机。已有可用的 PX4 NuttX 工具链可跳过安装。首次安装时，从仓库根目录执行以下命令，安装完成后重新打开终端。

```bash
bash Tools/setup/ubuntu.sh --no-sim-tools
```

在仓库根目录执行以下整段命令。构建日志写入项目目录旁边，文件名包含实际提交号。若任何一步失败，先看日志中第一条具体报错。

```bash
(
  set -euo pipefail
  cd "$HOME/PX4-Hnuter-cg-tilt"
  git merge-base --is-ancestor 67b89d78cf8bc74aedd1a203dbf9829beb96eeb5 HEAD
  git diff --exit-code 67b89d78 HEAD -- src boards ROMFS platforms
  git diff --exit-code HEAD
  rev=$(git rev-parse --short=12 HEAD)
  {
    git rev-parse HEAD
    uname -m
    arm-none-eabi-gcc --version
    cmake --version
    python3 --version
    make cuav_7-nano_default
  } 2>&1 | tee "../cuav_7-nano_default-$rev.log"
)
```

若遇到 `arm-none-eabi-gcc: command not found`，先核对主机架构和工具链路径。仓库脚本在 x86_64 分支安装该编译器。若怀疑旧构建缓存，优先在新克隆目录复现。完整编译成功后再进行下一步。

## 3. 核验固件包

产物为 `build/cuav_7-nano_default/cuav_7-nano_default.px4`。在本次构建的仓库根目录运行以下命令，全部通过后会打印提交号、板号、镜像大小和 SHA-256。校验依据见 [板卡定义](../boards/cuav/7-nano/firmware.prototype) 和 [打包脚本](../Tools/px_mkfw.py)。

```bash
python3 - <<'PY'
import base64, hashlib, json, subprocess, zlib
from pathlib import Path
from xml.etree import ElementTree as ET

build = Path("build/cuav_7-nano_default")
fw = build / "cuav_7-nano_default.px4"
raw = fw.read_bytes()
pkg = json.loads(raw)
head = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
if pkg["magic"] != "PX4FWv1" or pkg["board_id"] != 7000:
    raise SystemExit("Wrong firmware format or board")
if pkg["git_hash"] != head:
    raise SystemExit("Firmware and checkout revisions differ")
image = zlib.decompress(base64.b64decode(pkg["image"], validate=True))
if not 0 < len(image) == pkg["image_size"] <= 1966080:
    raise SystemExit("Invalid image size")
metadata = zlib.decompress(base64.b64decode(pkg["parameter_xml"], validate=True))
if len(metadata) != pkg["parameter_xml_size"]:
    raise SystemExit("Invalid parameter metadata size")
xml = ET.fromstring(metadata)
for name in ("HNTR_CG_3D", "HNTR_CG_Y", "HNTR_S1_OFF_L", "HNTR_S1_OFF_R"):
    nodes = xml.findall(f".//parameter[@name='{name}']")
    if len(nodes) != 1 or float(nodes[0].attrib["default"]) != 0:
        raise SystemExit(f"Check parameter {name}")
print("PASS", head, pkg["board_id"], len(image), "bytes")
print(hashlib.sha256(raw).hexdigest(), fw)
PY
```

如提交号不符，检查编译后是否切换过分支、是否拿到了旧产物。脚本直接读取固件包内嵌的参数表。参数缺失时可对照构建目录的 `parameters.xml` 和源码中的参数定义。飞控中保存的实际参数需单独回读。

## 4. 本次改动和参数约定

四个新增参数均在解锁时读取。标定参数在上锁状态修改，下一次解锁时生效。关闭三轴重心模式与关闭倾转零位补偿是两个独立操作。

| 新参数 | 默认值 | 含义 |
|---|---:|---|
| `HNTR_CG_3D` | 0 | 0 使用旧版俯仰配平及分配器 Z 力臂项，1 启用三轴重力矩 |
| `HNTR_CG_Y` | 0 m | FRD 机体系右向为正，三轴模式下参与滚转和偏航配平 |
| `HNTR_S1_OFF_L` | 0° | 左侧一级倾转，Servo 2，当前映射 MAIN9 |
| `HNTR_S1_OFF_R` | 0° | 右侧一级倾转，Servo 1，当前映射 MAIN8 |

**三轴重心。** 控制器按 `r × (Rᵀ·[0, 0, mg])` 计算重力矩，继续叠加 `HNTR_PITCH_BIAS`。三轴模式把分配器中原有的水平力与 Z 力臂耦合项置零，分配和残差反算同步采用这一处理。该选择也会改变水平加速时的力矩响应，需要在仿真中单独核对。检查大姿态时的偏航力矩限幅和正反向响应。

**一级零位。** 参数代表逻辑指令为零时的物理偏角，推力向机头偏为正，两侧统一按机体方向记录。分配器先用目标物理角减去偏角，再做角度分支选择、限位和限速，反算时加回偏角。PWM 反向由输出层处理。上电目测的约 5° 仍需左右分别测量。输出反算是模型估计，物理角度以实测为准。

**旧机参数。** 第 53 号日志记录 `HNTR_MASS=6.0`、`HNTR_CG_X=0.013`、`HNTR_CG_Z=0`、`HNTR_PITCH_BIAS=0.09`。这些值和机型启动默认值有差异。约 55 mm 是含既有配平影响的等效结果，直接叠加可能重复补偿。实重约 6.5 kg、零位和重心拟合值均待独立标定。本次提交只增加重心和零位功能，质量、推力曲线与电压补偿另行处理。

## 5. 验证记录与后续交接

- **Windows 离线检查已通过。** 从新旧源码提取计算段，比较 20,000 组默认设置的舵机指令与重力矩，检查三轴叉积、5,000 个扫角采样、接管初始值、限速和 ±180° 边界。临时测试程序未随分支提交。Windows 上的 WSL 2 返回 `HCS_E_SERVICE_NOT_AVAILABLE`，因此整板构建转交 Ubuntu。
- **仿真待验证。** 先对照四个新参数均为零的基线，再分别检查一级零位和三轴模式。对比相同输入下的 `hnuter_control_status.torque_gravity`、`torque_bias`、`torque_trim` 和 `hnuter_allocator_status.pitch_unallocated_nm`、`tail_limited`。特别检查非零 Z 偏移下的水平加速工况。
- **无桨台架待验证。** 后续实机阶段先备份原固件和实机参数，拆除全部桨叶并固定机体。分别核对两侧逻辑零角和实际偏角、回零重复性、转向、接管连续性及机械余量。发现反向、突跳、卡滞或顶到限位时停止测试。恢复旧模型可将四个新增参数归零，其他改过的值按实机备份恢复。
- **NUC 联调待处理。** 独立工程 `offboard_sysid_v1/launch.py` 仍按 69 项参数和 6.0 kg 检查 `firmware_reference.json`。当前检查未覆盖这四项。使用新配置前应同步更新参考文件、数量和质量校验，保留逐项回读。

源码入口见 [参数定义](../src/modules/mc_rate_control/hnuter_control_params.c)、[姿态控制器](../src/modules/mc_rate_control/HnuterControl.cpp)、[控制分配器](../src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessHnuter.cpp) 和 [机型启动配置](../ROMFS/px4fmu_common/init.d/airframes/4051_gz_hnuter)。

交接回报请注明 Ubuntu 版本、主机架构、工具链版本、Git 提交号、编译结果和校验输出。若编译失败，附第一条报错及其上下文和完整日志。

## 6. Ubuntu 编译与 SITL 验证回报（2026-12-17）

已完成 `cuav_7-nano_default` 整板构建、固件包核验以及 6.5 kg 偏心 / `+10°` 一级倾转零偏 Gazebo SITL 闭环验证，详见 [cg_tilt_sitl_validation_20261215/README.md](flight_test_records/cg_tilt_sitl_validation_20261215/README.md)。

- **构建环境**：Ubuntu 24.04.3 LTS (`x86_64`)，`arm-none-eabi-gcc 13.2.1 20231009`，CMake `3.28.3`，Python `3.12.3`
- **缺失依赖修复**：提交 `cc328f7fd1b19d1f9d80b36aaffc78aa3b3d1eb3` 补齐仓库漏提交的 `pydronecan/dronecan/dsdl` 解析模块（未修改飞控源码）
- **固件包校验结果**：`PASS`，`board_id = 7000`，FLASH 镜像 `1,886,932` / `1,966,080` bytes（`95.97%`），四个新增参数默认 `0` 校验通过
- **`.px4` SHA-256**：`85fcec8855a623306facf01f80b89d7bc2801adaa9cd54f83b67be59301cc388`
- **关键实机提醒**：当前固件 `gravity_torque = +r × F_g`（未取负号），因此 `HNTR_CG_X/Y/Z` 需按 $-\mathbf{r}_{\text{CG}}$ 输入（后偏 `+`、左偏 `+`、下偏 `-`）；`HNTR_S1_OFF_L/R` 推力前倾为正，SITL 对照验证起飞前冲由 `+69.7 cm` 降至 `-15.3 cm`，Roll 60° 姿态耦合误差由 `(-3.76°, -7.30°, +8.27°)` 降至 `(-0.87°, +0.23°, -0.19°)`。
