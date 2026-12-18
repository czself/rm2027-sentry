# 自动跟随学习与本机核对记录

2026-11-05 更新。本文件由本轮新增，不覆盖原有协议或哨兵方案。

- [完整学习网页](/home/sz/robomaster-autoalign-learning/docs/webui/index.html)
- [本机三端与优先问题](/home/sz/robomaster-autoalign-learning/docs/webui/actual-project.html)
- [前三步实操手册](/home/sz/robomaster-autoalign-learning/docs/00B_前三步实操手册.md)
- [第四步：云台静态闭环](/home/sz/robomaster-autoalign-learning/docs/webui/step04.html)
- [第五步：跟踪稳定性](/home/sz/robomaster-autoalign-learning/docs/webui/step05.html)
- [第六步：静态弹道](/home/sz/robomaster-autoalign-learning/docs/webui/step06.html)
- [第七步：延迟与平移预测](/home/sz/robomaster-autoalign-learning/docs/webui/step07.html)
- [第八步：旋转与选板](/home/sz/robomaster-autoalign-learning/docs/webui/step08.html)
- [第九步：己方运动与整车集成](/home/sz/robomaster-autoalign-learning/docs/webui/step09.html)
- [第十步：可靠性验收](/home/sz/robomaster-autoalign-learning/docs/webui/step10.html)

以上是本机绝对路径。异机使用完整资料包，不假定这些文件已经包含在 c-board 仓库中。

## 已确认的三端职责

本地 c-board：`/home/sz/coderepo/RM2027/RM2027/c-board`。
视觉小主机：`myself@10.101.4.69:/home/myself/ros_ws`。
导航/仿真：`sz@10.101.5.100`。

## 本轮结论

本机上位机发送 0xA5/52 字节目标状态，MCU 从云台系 x/y/z 形成相对几何角；不是公开 2025 示例的 cmd_gimbal 绝对角链。

现有保存角点 80 组拟合 RMS 约 3.09 px；原图重检 73 张拟合约 1.73 px。样本与角点不同，不直接视为精度提升；候选需复核，尚未部署。完整原始照片、报告与逐图误差已保存在学习资料目录。

固定相机外参不能自动消除云台自身转动对跟踪的影响；tracker.position 的 xy 为模型中心，而当前 MCU 主跟随段直接使用它，未来目标板选点与弹道职责仍需完善。

三个现有主机逻辑测试 vision_protocol、vision_link_state、vision_align 通过；尚未进行真实运动/投送、独立测距或命中验收，未改写业务源码或运行配置。原有未提交改动保留。
