# 模型对齐记录

## 结论

- 仿真入口：`assets/mjcf/piper_mujoco/scene.xml`
- 主模型：`assets/mjcf/piper_mujoco/PIPER.xml`
- attach 前缀：`item_1/`
- 场景位置：`scene.xml` 中 `body name="item_1"` 位于 `pos="0.0 0.0 0.0"`
- 相机：`item_1/wrist_cam` 转发为 `image/hand`；`left_pillar`、`top`、`angle` 为场景级固定相机
- GLB：`assets/glb/piper.glb`，仅作为 Web / 可视化交付资产
- 夹爪：Forge/MuJoCo `gripper` 为两指总开口 `0..0.105 m`；actuator `gear=2` 映射到保留原限位/equality 的 `joint7/8`

## 记录

- 2026-05-12：基于既有 Forge runtime Agilex Piper 示例和本仓 MJCF 资产建立 Agilex Piper 仿真资产与 workflow 配置；仿真 SSOT 以 `assets/mjcf/piper_mujoco/scene.xml` 为准。真机方向、零位、限位待后续实机资料复核。验收记录。
- 2026-12-02：根据 `S-V1.8-6` 实机 `GetArmEndPoseMsgs()` 与 `piper_sdk` `C_PiperForwardKinematics(dh_is_offset=0x01)` 复核，原 `PIPER.xml` 沿用了 `< S-V1.6-3` 旧版 DH（缺少 `joint2/joint3` 的 `+2° / -2°` 偏置），并在 URDF 对齐 MJCF 时覆盖掉了上游 `piper_description_v100.urdf` 的该项修正，造成约 `10 mm` 正解误差。现已同步修正 `assets/urdf/piper_with_gripper.urdf`、`assets/mjcf/piper_mujoco/PIPER.xml` 及 `Variant/` 下 MJCF 的 `link2/link3` 姿态，使 URDF、MJCF 与真机驱动默认 `dh_is_offset=0x01` 保持一致（`link6` 仅保留上游 `v100` `joint6.z = 0.0014165 m` CAD 法兰偏移，与解析 DH 残差约 `1.42 mm`）。
