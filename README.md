# rflysim-aruco-landing

RflySim「28com」无人机作业第二项的补丁：扎破气球后升安全高度、沿原航路返航、重新识别地面
ArUco，视觉伺服对准后降落。

仓库里只有改动过的源文件。原始工程（RflySim 场景、SLAM、规划器、`mission_pkg` 框架）由课程
提供，不在本仓库内。

---

## 部署

**前提**：Windows 10/11；RflySim（`C:\PX4PSP`）＋课程提供的 `28com_sim`；WSL 发行版
`RflySim-20.04`；ROS Noetic。

**基线校验**（对不上就别往下走）：

```
28com_uav.zip   139,518,439 字节
SHA256  EA02C9430FA88C20806D2E2ADAFEBCC9364A1D39196B2967AB116CBC1BCA039C
```

**放文件**：本仓库目录结构与 `28com_sim` 一致，直接覆盖。

```
28com_sim\UAV_demo\
├─ Build_src.sh                                     覆盖
└─ 28com_uav\src\mission_pkg\
   ├─ CMakeLists.txt                                覆盖
   ├─ config\full_competition.xml                   覆盖
   ├─ include\nodes\action\visual_servo_land.h      新增
   ├─ include\nodes\perception\aruco_detector.h     覆盖
   └─ src\nodes\
      ├─ action\visual_servo_land.cpp               新增
      └─ perception\aruco_detector.cpp              覆盖
```

```bat
REM 在 28com_sim 目录下执行
xcopy /E /Y /I  <本仓库>\UAV_demo  UAV_demo\
```

**编译**：

- 工程还没解压（只有 zip）→ 先把 `Build_src.sh` 第 5 行 `unzip` 取消注释，跑一次
  `WinWSLRunBuildSrc.bat`，再注释回去；
- 已经解压过 → 直接跑 `UAV_demo\WinWSLRunBuildSrc.bat`。

**运行**：

```bat
28com_SITL\UAVSITL.bat        REM 等 RflySim3D / CopterSim / QGC / PX4 SITL 就绪
UAV_demo\WinWSLRunDemo.bat    REM 起任务端
```

**验收**（全部对得上就算复现成功）：

- [ ] `[ArucoDetector]: Tracking ID:xx` —— 返航后重新识别到码
- [ ] `[VisualServoLand]: Aligned (off=...)` —— 对准成功、开始下降
- [ ] 下降连续，不长时间原地打转
- [ ] `[Land]: Landed and disarmed.`
- [ ] 飞机落在标记范围内，机头大致与标记边平行

---

## 备注

- **改了什么**：重写 `full_competition.xml` 尾段、新增 `VisualServoLand`、重写 `ArucoDetector`；
  细节见首次 commit 的 message。
- **效果**：降落段 102.4 s → 11.2 s，丢失告警 52 条 → 1 条，交接残差 4.2 cm。
- **参数**：全在 XML 的 `<VisualServoLand/>` 里，改完不用重编译，重启任务节点即可；最终用的是
  `align_tol_m=0.07`、`descend_speed=0.15`。
- **三个坑**：贴地检测不到 → 机身阴影，用 `equalizeHist` 兜底；下降犹豫 → 丢帧 + 逐帧重判，
  改成对准上锁；越飞越偏 → `sign_body_x` / `sign_body_y` 符号反了。
- **构建**：新增 `.cpp` 靠 `CONFIGURE_DEPENDS` 自动扫描；`Build_src.sh` 的 `unzip` 会覆盖改动，已注释。

仅用于学习与复现，原始工程版权归课程及原作者。
