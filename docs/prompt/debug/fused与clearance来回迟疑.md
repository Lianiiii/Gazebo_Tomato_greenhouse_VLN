# fused与clearance触发转向来回摇摆问题

## 上下文
- 上次debug看/home/ylubt2204/tomato_ws/docs/prompt/debug/pointgoaldebug.md
- 本次问题描述：在场景如bot面对metal很近的时候，目标点在metal后面要绕过metal，此时正常触发原地旋转，但是如果此时fused或者clearance选择左转（右转是垄沟较空旷，左转是小道较狭窄）绕过，明明navdp回访中给出的轨迹是很好的绕过窄道的先前进再右转绕过metal的轨迹，但是bot的反应是先触发无安全轨迹左旋转，结果有轨迹之后又右旋转，按理来说应该前进，因为navdp给出的轨迹就是前进。结果就是右旋转之后又触发无安全轨迹左旋转，然后反复摇摆。

## 需求
- 需要你排查出现现象的原因，并想办法解决
- 我的初步判断是他没有很正确的执行一些前进后左右拐的轨迹，而是直接选择旋转？  

## 限制
- 由于现在其实运行效果已经很不错了，控制啥的也都没出什么问题，所以尽量不要修改到一些重要部分导致连动都动不了。

## 排查结论（本轮）
- 根因：NavDP「先前进再绕行」好轨常被 `clearance_min=0.16` 硬拒绝 → `n_survivor=0` 进入左旋 sticky；偶发 survivor 后 MPC 跟弯轨（观感右拐），下一拍又全拒回左旋，形成摇摆。
- 修法（最小改动，不改 NavDP server / MPC）：
  1. **软接受**：全硬拒但 `clearance >= soft_min(0.08)` 时降速跟轨（`v_scale=fallback_v_scale`），不立刻旋转。
  2. **前进粘滞**：连续 `drive_hold_frames=3` 帧真堵才允许重新原地转。
- 相关文件：`safe_traj_rerank.py`、`c1_control_state.py`、`navdp_pointgoal_client.py`。
- 旋钮：`--soft_min`、`--drive_hold_frames`。
