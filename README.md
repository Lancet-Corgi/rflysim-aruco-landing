# RflySim 28com — UAV 自主返航与二维码视觉伺服精准降落

> **English**: A patch set for the RflySim "28com" UAV competition demo. After popping a
> balloon, the UAV climbs to a safe altitude, flies back along the planned route through a
> gate, re-detects a ground ArUco marker with a downward-facing camera, and lands on it
> using pixel-based visual servoing.

本仓库**只包含本次作业中修改或新增的源文件**，原始仿真工程（RflySim 场景、SLAM、规划器、
检测器、`mission_pkg` 框架等）由课程提供，不在本仓库内。

---

## 1. 这个补丁做了什么

原任务树在"扎破气球"之后只执行「飞回一个固定坐标 + `AUTO.LAND`」，既没有走原航路，
也完全没有使用地面二维码的信息。本补丁把这一段替换为完整的闭环降落流程：

```
扎破气球
  → 升到安全高度 1.8 m，退回原航路终点
  → 降回穿框高度 1.0 m
  → 用规划器重新穿过方框（绕障，不用直线）
  → 飞到二维码上方 1.8 m
  → 一边持续检测 ArUco，一边视觉伺服对准并限速下降
  → 近地交接给 Land，落地熄火
```

主要改动：

| 文件 | 改动 |
|---|---|
| `config/full_competition.xml` | 重写 61–128 行的尾段（第 14–18 步） |
| `src/nodes/action/visual_servo_land.cpp/.h` | **新增**视觉伺服降落节点（约 300 行） |
| `src/nodes/perception/aruco_detector.cpp/.h` | 重写：持续输出像素目标 + 三级检测策略 |
| `CMakeLists.txt` | `file(GLOB)` 增加 `CONFIGURE_DEPENDS`，新增 `.cpp` 无需手动重跑 CMake |
| `Build_src.sh` | 注释掉 `unzip -o 28com_uav.zip`，避免编译时覆盖修改过的源码 |

实测效果（同一套参数，三轮迭代）：

| 指标 | 改前 | 改后 |
|---|---|---|
| 对准成功 → 落地熄火 耗时 | 102.4 s | **11.2 s** |
| 目标丢失告警（2 s 节流） | 52 条 | **1 条** |
| 交接高度处水平残差 | — | **4.2 cm**（进一步调参后四足落于标记四角内） |

---

## 2. 环境要求

| 项目 | 要求 |
|---|---|
| 操作系统 | Windows 10 / Windows 11（两者均实测可用） |
| 仿真环境 | RflySim（`C:\PX4PSP`），含本课程提供的 `28com_sim` 工程 |
| WSL | 发行版 `RflySim-20.04`（WSL1 即可，无需切 WSL2） |
| ROS | ROS Noetic |
| 其他 | RflySim3D、CopterSim、QGroundControl、VcXsrv |

**基线校验**：本补丁基于课程随附的 `UAV_demo\28com_uav.zip`，请确认手中的包一致：

```
文件名 : 28com_uav.zip
大小   : 139,518,439 字节
SHA256 : EA02C9430FA88C20806D2E2ADAFEBCC9364A1D39196B2967AB116CBC1BCA039C
```

PowerShell 校验命令：

```powershell
Get-FileHash "28com_sim\UAV_demo\28com_uav.zip" -Algorithm SHA256
```

> 若哈希不同，说明课程包版本有差异，本补丁可能无法直接套用（节点基类或话题名可能已变）。

---

## 3. 部署到另一台机器

### 3.1 还原目录结构

本仓库的目录结构与 `28com_sim` **完全一致**，把仓库内容按原路径覆盖到 `28com_sim` 即可：

```
28com_sim\
└─ UAV_demo\
   ├─ Build_src.sh                                     ← 覆盖
   └─ 28com_uav\src\mission_pkg\
      ├─ CMakeLists.txt                                ← 覆盖
      ├─ config\full_competition.xml                   ← 覆盖
      ├─ include\nodes\action\visual_servo_land.h      ← 新增
      ├─ include\nodes\perception\aruco_detector.h     ← 覆盖
      └─ src\nodes\
         ├─ action\visual_servo_land.cpp               ← 新增
         └─ perception\aruco_detector.cpp              ← 覆盖
```

命令行方式（在 `28com_sim` 目录下执行）：

```bat
xcopy /E /Y /I  <本仓库路径>\UAV_demo  UAV_demo\
```

### 3.2 首次编译

若 `UAV_demo\28com_uav` 尚未解压（只有 `28com_uav.zip`），**先用原始脚本解压一次**：

1. 临时把 `Build_src.sh` 第 5 行的 `unzip -o 28com_uav.zip` 取消注释；
2. 运行 `UAV_demo\WinWSLRunBuildSrc.bat`，等 `catkin_make` 结束；
3. 再把该行注释回去（或直接用本仓库的 `Build_src.sh` 覆盖）。

若工程已经解压过，直接运行：

```bat
UAV_demo\WinWSLRunBuildSrc.bat
```

该批处理会启动 WSL、加载 ROS 环境并执行 `catkin_make`，**不需要手动进入 WSL 编译**。

### 3.3 运行

```bat
REM 1. 先启动仿真平台，等待 RflySim3D / CopterSim / QGC / PX4 SITL 就绪
28com_SITL\UAVSITL.bat

REM 2. 再启动任务端（传感器、SLAM、规划、检测、任务树）
UAV_demo\WinWSLRunDemo.bat
```

### 3.4 预期现象

1. 起飞 → 飞到起点 → 识别方框 → 规划穿框；
2. 飞到二维码上方（去程顺手识别一次，日志出现 `ARUCO ID DETECTED`）；
3. 掉头、反向穿框回到出发侧，转向小车方向等待红气球；
4. 视觉伺服接近并扎破气球（`SPRINTING` 后气球消失）；
5. **（本补丁开始）** 升到 1.8 m → 回起点 → 降到 1.0 m → 规划反向穿框；
6. 到二维码上方后，`ArUco Camera Feed` 窗口持续出现绿色 `ID xx` 与中心圆点；
7. 飞机缓慢对准、下降，最后 `Land: Landed and disarmed.`，行为树退出。

### 3.5 验收清单

- [ ] 终端出现 `[ArucoDetector]: Tracking ID:xx ...`（返航后重新识别成功）
- [ ] 终端出现 `[VisualServoLand]: Aligned (off=...)`（对准成功，开始下降）
- [ ] 下降过程连续，无长时间原地打转
- [ ] 终端出现 `[Land]: Landed and disarmed.`
- [ ] 飞机落在标记范围内，机头大致与标记边平行

---

## 4. 关键参数

全部在 `config/full_competition.xml` 的 `<VisualServoLand .../>` 里，**改完不需要重新编译**，
重启任务节点即可生效：

| 参数 | 默认 | 说明 |
|---|---|---|
| `align_tol_m` | 0.10 | 水平对准判据（米）。调小更精准但更难满足 |
| `align_stable_time` | 0.6 | 连续对准多久才允许下降（秒） |
| `data_hold` | 0.4 | 短暂丢帧沿用上一帧的最长时间（秒） |
| `descend_speed` | 0.20 | 下降速度（m/s），调小更柔和 |
| `freeze_alt` | 0.45 | 低于该高度后只垂直下降，不再追像素 |
| `max_horizontal_speed` | 0.40 | 水平速度限幅（m/s） |
| `max_vz` | 0.35 | 垂直速度限幅（m/s） |
| `min_altitude` / `max_altitude` | 0.30 / 2.00 | 高度边界 |
| `lost_handover_alt` | 0.55 | 低于该高度且丢失目标时，直接交给 `Land` |
| `search_delay` / `search_amplitude` | 5.0 / 0.35 | 丢失后摆头搜索的延迟与幅度 |
| `yaw_align` / `yaw_tol` / `yaw_max_correction` | true / 0.08 / 0.80 | 用二维码朝向修正机头 |

> 实机调参时最终用的是 `align_tol_m=0.07`、`descend_speed=0.15`。

---

## 5. 算法要点

### 5.1 像素偏差 → 米级偏差

下视相机光轴垂直地面，设离地高度 `h`，像素偏差可反解为地面偏移：

```
off_right = (u - cx) * h / fx
off_down  = (v - cy) * h / fy
```

再按安装方向映射到机体轴（本平台为 `off_fwd = -off_down`、`off_left = -off_right`）。
**对准判据必须用米而不是像素**：像素误差 ∝ 1/h，低空时判据会自动收紧到无法满足。

### 5.2 三级检测

| 级别 | 方法 | 解决的问题 |
|---|---|---|
| 1 | 原图整幅检测 | 常规情况，快 |
| 2 | 直方图均衡后再检测 | 贴近地面时机身阴影在标记上形成亮度梯度，位解码失败 |
| 3 | 以最近一次位置为中心裁剪放大 3 倍 | 远距离时标记只有 40 余像素，整幅检测丢帧 |

### 5.3 带安全约束的状态机

| 状态 | 触发 | 行为 |
|---|---|---|
| ALIGN | 初始 | 水平纠偏，不下降 |
| DESCEND | 偏差 < `align_tol_m` 且持续 `align_stable_time` | 上锁，持续下降，不再逐帧重判 |
| 短暂丢帧 | < `data_hold` | 沿用上一帧，继续下降 |
| 真丢失 | > `data_hold` | 解锁、悬停；超过 `search_delay` 摆头搜索 |
| 低空冻结 | `z < freeze_alt` | 只垂直下降 |
| 近地交接 | 低于 `lost_handover_alt` 且丢失 | 直接交给 `Land` |

**为什么要"上锁"**：若每帧都重判"是否对准"，低空时像素抖动会反复打断判定，飞机会停在半空
犹豫不下；实测同一段 1.7 m → 0.4 m 的下降，上锁前耗时 98 s、丢帧 52 次，上锁后降到 11 s、1 次。

---

## 6. 已知问题与排查

| 现象 | 可能原因 | 处理 |
|---|---|---|
| `Tracking ID` 一直不出现 | 二维码不在视野内 / `sensor2` 话题不对 | 看 `ArUco Camera Feed` 窗口是否为黑图；确认 `Config.json` 中 SeqId 2 为下视相机 |
| 飞机在码上方"往一边飘"、偏差越来越大 | 相机安装方向符号反了 | 在 XML 里把 `sign_body_x` 或 `sign_body_y` 从 `-1` 改成 `1` |
| 一直悬停不下降 | 偏差始终大于 `align_tol_m` | 把 `align_tol_m` 调到 0.15 试试，或检查 `off=` 日志 |
| 新增节点没被编译 | CMake 未重新扫描 | 已通过 `CONFIGURE_DEPENDS` 解决；若仍失败，手动 `catkin_make --force-cmake` |
| 编译后代码被还原 | `Build_src.sh` 的 `unzip` 覆盖了源码 | 确认 `Build_src.sh` 中该行已注释 |
| 贴地时检测不到（画面里明明有码） | 机身阴影造成亮度梯度 | 已由第二级检测兜底；如仍失败可再调 `minMarkerPerimeterRate` |

---

## 7. 声明

- 本仓库仅包含本次作业中**修改与新增**的源文件，用于学习交流与方法复现。
- 原始仿真工程（RflySim、`mission_pkg` 框架、场景与检测器等）版权归课程及原作者所有，不在本仓库内分发。
- 代码按现状提供，未在课程环境之外的平台上验证。
