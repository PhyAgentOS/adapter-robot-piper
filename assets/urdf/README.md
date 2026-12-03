# Agilex Piper URDF

`piper_with_gripper.urdf` 是 Piper 单臂加夹爪模型，不包含相机、桌子或其他场景资产。mesh 使用本目录内的相对路径，因此无需 ROS package 索引即可由 Pinocchio 等工具直接加载。

## 来源

- 上游包：`piper_description` 1.0.0
- 上游文件：`urdf/piper_description_v100.urdf`
- 源文件 SHA-256：`f45e318ad58339945e5845f4e7a6db22dd334c1f8d4f1f1004285b6fd3be8529`
- 本地源文件时间：2026-03-04
- 随上游仓库提供的许可：MIT；完整文本见 `LICENSE.piper_ros-noetic`

本仓直接交付已整理好的 URDF 与 mesh；重新从上游导入需使用内部资产流水线，不在本开源包脚本中提供。

## 关节

机械臂关节为 `joint1`～`joint6`；夹爪由两个 prismatic 关节 `joint7`、`joint8` 描述，其中 `joint8` 通过 URDF mimic 约束跟随 `joint7`（`joint8 = -joint7`），与 MJCF equality 约束一致。Forge 中的 `gripper` 是由这两个关节合成的两指总开口米值（`joint7 - joint8`，范围 `0..0.105 m`），并不是 URDF 关节名。

为保证 Pinocchio 与交付 MJCF、以及真机驱动（`C_PiperInterface_V2` 默认 `dh_is_offset=0x01`，对应 `≥ S-V1.6-3` 固件）三者同构，`joint1`～`joint8` frame 与交付 MJCF body 局部 `pos/quat` 一一对应，并保留上游 `piper_description_v100.urdf` 中 `joint2`/`joint3` 的 `+2° / -2°` DH 偏置修正，同时增加 `link6 -> tcp` 的固定末端 frame（局部 +Z `0.13503 m`）。

> 注：上游 `piper_description_v100.urdf`（及对应 `link5.dae` / MJCF `link5` 网格）在 `joint6` 处保留了 `z = 0.0014165 m` 的 CAD 法兰偏移，因此与 `piper_sdk` 6 参数解析 DH（`d6 = 0.091 m`）存在约 `1.42 mm` 常量残差。若实机仍运行 `< S-V1.6-3` 旧固件（`dh_is_offset=0x00`），需升级固件或使用对应旧版 DH 模型。
