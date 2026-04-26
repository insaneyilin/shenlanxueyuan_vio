# ch2_imu Homework

本文件仅包含作业描述，作业解答见 `ch2_imu/hw/Solution.md`。

## VIO-hw2 基础作业（必做）

### Task 1: Allan 方差标定曲线

- 设置 IMU 仿真代码中的不同参数，生成 Allan 方差标定曲线。
- 可使用以下工具：
  - https://github.com/gaowenliang/imu_utils
  - https://github.com/rpng/kalibr_allan

### Task 2: 中值积分替换欧拉积分

- 将 IMU 仿真代码中的欧拉积分替换为中值积分。
- 对比替换前后轨迹与误差变化，并给出分析。

## VIO-hw2 提升作业（选做）

阅读并整理以下论文，撰写总结与关键推导：

- 2013 BMVC, Steven Lovegrove,  
  **Spline Fusion: A continuous-time representation for visual-inertial fusion with application to rolling shutter cameras**

## 交付建议

- 结果整理写入：`ch2_imu/hw/Solution.md`
- 代码放在：`ch2_imu/hw/codes/`
