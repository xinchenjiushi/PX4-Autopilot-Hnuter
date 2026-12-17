# Hnuter `hnuter-cg-tilt` 分支：Ubuntu 实机编译核验与 6.5 kg 偏心 / 零偏 SITL 验证报告

> 日期：2026-12-15 ～ 2026-12-17  
> 目标分支：`hnuter-cg-tilt`  
> 目标飞控：`CUAV 7 Nano`（`cuav_7-nano_default`，`board_id = 7000`）  
> 实机基线：`f8a3ad8ad46cd7dbed037b53e4d9d6d3b713a7fc`（第 53 号实飞日志）

---

## 1. Ubuntu 整板编译与 `.px4` 固件包核验结果

### 1.1 构建缺陷修复（全新克隆必现）
在全新克隆 `hnuter-cg-tilt` 后执行 `make cuav_7-nano_default` 时，`libuavcan_dsdlc` 报 `ModuleNotFoundError: No module named 'dronecan.dsdl'`。
根因是初始快照提交（`91732326`）导入 `pydronecan` 时其 `.gitignore` 忽略了 `dsdl/` 目录，后续提交（`6c9a6d38`）虽修正了 `.gitignore` 规则但未补交 `dronecan/dsdl/`。  
本次已在提交 `cc328f7fd1b19d1f9d80b36aaffc78aa3b3d1eb3` 中从上游 `dronecan/pydronecan`（MIT License）补齐 `src/drivers/uavcan/libdronecan/libuavcan/dsdl_compiler/pydronecan/dronecan/dsdl/`（5 个 Python 解析器文件，未改动任何飞控控制逻辑），根治全新克隆无法编译 NuttX 固件的问题。

### 1.2 构建环境与校验输出

| 项目 | 结果 |
|---|---|
| 操作系统 / 架构 | Ubuntu 24.04.3 LTS / `x86_64` |
| 交叉编译器 | `arm-none-eabi-gcc (15:13.2.rel1-2) 13.2.1 20231009`（与第 53 号日志一致） |
| CMake / Python | CMake `3.28.3` / Python `3.12.3` |
| 构建提交（`HEAD`） | `cc328f7fd1b19d1f9d80b36aaffc78aa3b3d1eb3`（相对 `d20e1c07` 仅补齐 `pydronecan/dronecan/dsdl`） |
| 产物路径 | `build/cuav_7-nano_default/cuav_7-nano_default.px4`（`1,767,077` bytes） |
| 板号 / 格式校验 | `PX4FWv1`，`board_id = 7000`（PASS） |
| FLASH 镜像大小 | `1,886,932` / `1,966,080` bytes（`95.97%`，PASS） |
| 新增参数表校验 | `HNTR_CG_3D`、`HNTR_CG_Y`、`HNTR_S1_OFF_L`、`HNTR_S1_OFF_R` 全部存在且默认值均为 `0`（PASS） |
| `.px4` 文件 SHA-256 | `85fcec8855a623306facf01f80b89d7bc2801adaa9cd54f83b67be59301cc388` |

---

## 2. Gazebo SITL 闭环验证（6.5 kg 偏心模型 + 60° 大姿态 + 10° 零偏）

在 Gazebo 中通过 `repro/hnuter-cg-sitl.patch` 将整机设为 `6.5 kg`、中立重心在 `base_link` FLU 为 `[-0.060, +0.009, -0.005] m`（对应 FRD `[-0.060, -0.009, +0.005] m`，与实飞多姿态辨识结果一致），使用如下参数验证 `Roll 60°` 与 `Pitch 60°` 静态保持任务：

```bash
HNTR_MASS=6.5, HNTR_CG_3D=1
HNTR_CG_X=0.060, HNTR_CG_Y=0.009, HNTR_CG_Z=-0.005   # 见第 3 节符号说明
HNTR_L1=0.41, HNTR_L2=0.708
HNTR_TAU_R=5.0, HNTR_TAU_P=10.0, HNTR_TAU_Y=10.0
EKF2_MAG_TYPE=6
```

### 2.1 基准测试：6.5 kg 偏心模型 60° 姿态跟踪（`0°` 主倾转偏角）

![6.5kg偏心模型60度跟踪误差分析](01_60deg_tracking_error_6p5kg.png)

- **悬停稳定（35–39 s）**：Roll 误差 `-0.01°`（RMS `0.03°`）、Pitch 误差 `-0.59°`、三维位置 RMSE `4.83 cm`、`wRMS = 0.025 rad/s`。
- **Roll 60° 保持（19–23 s）**：Roll 均值 `+60.02°`（误差 `+0.02°`，RMS `0.90°`）、Pitch 误差 `+1.25°`、三维位置 RMSE `7.77 cm`；三轴力矩残差 `tc - tg = [-0.009, -0.048, +0.051] N·m`，3D 重心前馈与实测重力矩贴合到 `0.05 N·m` 以内。
- **Pitch 60° 保持（51–55 s）**：三维位置 RMSE `3.90 cm`，但出现 `+1.49 N·m` 滚转残差（Roll 静差 `+10.75°`、Pitch 静差 `+4.46°`、`wRMS = 0.332 rad/s`），源于大主倾转角下的 `1.45 kg` 前旋翼臂动重心变化、`model.sdf` 左副关节固有 `+3.4°` 安装偏角以及姿态积分项 `HNTR_ATT_I_* = 0`。

### 2.2 主倾转机械安装零偏对照验证（`+10.0°` 前倾零偏：`HNTR_S1_OFF_L/R`）

在 `model.sdf` 中将左右主倾转臂 `l2` / `r2` 绕主倾转轴整体前倾 `+10.0°`（零指令下产生约 `11.1 N` 前向寄生推力），对照 **0° 基准**、**+10° 不补偿（`0°`）**、**+10° 补偿（`HNTR_S1_OFF_L/R = 10.0`）** 三组完整 60° 测试：

![+10度主倾转零偏补偿对比](02_primary_tilt_10deg_offset_comparison.png)

| 指标 | 0° 偏角基准 | +10° 偏角未补偿 | **+10° 偏角 +10° 补偿** | 改善效果 |
|---|---:|---:|---:|---|
| **起飞机头前冲峰值（0–10 s）** | `-16.4 cm` | **`+69.7 cm`** | **`-15.3 cm`** | 起飞前冲彻底消除，回归基准 |
| **悬停机头前向偏移（35–39 s）** | `+1.1 cm` | **`+16.7 cm`** | **`-0.34 cm`** | 悬停前向静差压至 `< 0.4 cm` |
| **悬停指令前向力 `F_body[0]`** | `-0.63 N` | **`-11.06 N`** | **`-0.57 N`** | 11 N 寄生推力消除 **95%** |
| **悬停主舵机指令 `S0(R) / S1(L)`** | `-0.13° / -1.08°` | `-9.87° / -11.82°`（位置环硬拖） | **`-10.04° / -11.03°`**（开环前馈） | 解锁瞬间即回正，无需攒积分 |
| **全程位置 RMSE / 最大值（7–71 s）** | `6.69 / 13.81 cm` | **`17.63 / 55.56 cm`** | **`5.97 / 11.52 cm`** | RMSE 降 **66%**，最大值降 **79%** |
| **悬停偏航静差 `e_R[2]`** | `+3.83°` | **`+10.46°`** | **`+3.50°`** | 偏航耦合静差完全消除 |
| **Roll 60° 保持姿态误差（R / P / Y）** | `+0.11° / +0.76° / -0.74°` | **`-3.76° / -7.30° / +8.27°`** | **`-0.87° / +0.23° / -0.19°`** | 大滚转下 7.3° 俯仰 & 8.3° 偏航耦合清零 |
| **悬停角速度抖动 `wRMS`** | `0.028 rad/s` | **`0.078 rad/s`** | **`0.022 rad/s`** | 稳态抖动降低 **72%** |

---

## 3. 实机刷写与调参必看注意事项

1. **`HNTR_CG_X/Y/Z` 符号约定（极其重要，防反向翻覆）**：
   - 本分支保留了与旧基线 `f8a3ad8a` 兼容的表达式 `gravity_torque = +Vector3f{cg_x, _cg_y, cg_z}.cross(gravity_force_body)`（未加负号）。
   - 因此无论 `HNTR_CG_3D = 0` 还是 `1`，参数实际输入的是 **$-\mathbf{r}_{\text{CG}}$**（即**后偏填 `+`、左偏填 `+`、下偏填 `-`**）。例如实测 FRD 重心为 `[-0.060, -0.009, +0.005] m` 时，应填 `HNTR_CG_X = +0.060`、`HNTR_CG_Y = +0.009`、`HNTR_CG_Z = -0.005`。
   - 刷机后拆桨上电水平静置，务必确认 `hnuter_control_status.torque_gravity[1] < 0`（低头配平力矩，对应尾电机向上推力）。
2. **`HNTR_TAU_P` / `HNTR_TAU_Y` 力矩限幅**：
   - 6.5 kg 且重心后偏 `6 cm` 时，仅静态俯仰/偏航重力矩即可达 `3.1 ～ 3.8 N·m`。第 53 号实飞日志中 `HNTR_TAU_Y = 0.8 N·m`，做大滚转角测试前必须同步放宽力矩限幅，并核对实际 `HNTR_L1` / `HNTR_L2`。
3. **主倾转零偏 `HNTR_S1_OFF_L/R`**：
   - 单位为度（`deg`），逻辑零位时物理推力朝机头（`+X`）倾斜为正；上锁状态下修改，下一次解锁时锁存生效。
4. **SITL 仿真磁力计说明**：
   - Gazebo SITL 下大滚转测试需设置 `EKF2_MAG_TYPE = 6`（仅地面初始化航向），规避 Gazebo/PX4 磁力计轴系映射问题导致的 EKF2 偏航发散（实机第 53 号日志已设 `EKF2_MAG_TYPE = 5`，不受影响）。

---

## 4. 目录文件清单

- `01_60deg_tracking_error_6p5kg.png`：6.5 kg 偏心模型 Roll/Pitch 60° 跟踪误差与力矩前馈诊断图
- `02_primary_tilt_10deg_offset_comparison.png`：+10° 主倾转安装偏角三组对照图
- `data/baseline_0deg_hold_both_20261215_162705.csv`：0° 偏角基准 ROS 2 跟踪记录
- `data/offset_10deg_uncomp_hold_both_20261215_171024.csv`：+10° 偏角未补偿记录
- `data/offset_10deg_comp_hold_both_20261215_171347.csv`：+10° 偏角 +10° 补偿记录
- `repro/hnuter-cg-sitl.patch`：6.5 kg 偏心 Gazebo 模型补丁
- `repro/hnuter-attitude-sitl.patch`：SITL 姿态测试 `FD_FAIL_R = 90` 补丁
