# ch2_imu Homework Solution

## VIO-hw2 基础作业

### Task 1: Allan 方差标定曲线

#### 0) 完整流程（基于 imu_utils）

1. **准备环境（ROS + catkin）**
   - 将 `imu_utils` 放入 `catkin_ws/src`，执行 `catkin_make`。
   - 使用静止 IMU 数据（官方建议约 2 小时）进行 Allan 分析。

2. **准备两组参数并生成数据**
   - 在仿真器中分别设置 Group1 / Group2 的噪声参数。
   - 导出 ROS bag 或等价 IMU 数据流（topic 如 `/imu0`）。

3. **运行 Allan 标定**
   - 启动数据回放：`rosbag play -r 200 <your_data.bag>`
   - 启动分析节点：`roslaunch imu_utils <your_config>.launch`
   - 在 launch 中配置：
     - `imu_topic`
     - `data_save_path`
     - `max_time_min`（建议 `120`）
     - `max_cluster`（如 `100`）

4. **提取关键输出参数**
   - 重点读取 `gyr_n, gyr_w, acc_n, acc_w`。
   - 注意单位一致性（`rad/s`、`deg/h` 需要统一后再比较）。

5. **做参数对比可视化**
   - 将“仿真设置值”和“标定估计值”整理到：
     - `ch2_imu/hw/data/hw1_param_comparison.csv`
   - 运行脚本：
     - `python ch2_imu/hw/scripts/plot_hw1_param_comparison_svg.py`
   - 生成图：
     - `ch2_imu/hw/figures/hw1_param_comparison.svg`

6. **做 Allan 曲线可视化对比**
   - 若 `imu_utils` 导出了两组曲线文件（`tau sigma` 两列），执行：
   - `python ch2_imu/hw/scripts/plot_allan_curve_compare.py --curve-a <group1_curve.txt> --curve-b <group2_curve.txt> --label-a group1 --label-b group2 --out ch2_imu/hw/figures/hw1_allan_curve_compare.png`

#### 1) 参数组 1

**仿真输入参数**

| param | value |
|------|------:|
| gyro_bias_sigma | 0.00005 |
| acc_bias_sigma | 0.0005 |
| gyro_noise_sigma | 0.015 |
| acc_noise_sigma | 0.019 |

**标定输出（换算后）**

- `225 / 206280 = 0.00109`
- `4848 / 206280 = 0.02350`

| param | value |
|------|------:|
| gyro_bias_sigma | 0.00109 |
| acc_bias_sigma | 0.00300 |
| gyro_noise_sigma | 0.02350 |
| acc_noise_sigma | 0.03000 |

#### 2) 参数组 2

**仿真输入参数**

| param | value |
|------|------:|
| gyro_bias_sigma | 0.00009 |
| acc_bias_sigma | 0.0009 |
| gyro_noise_sigma | 0.020 |
| acc_noise_sigma | 0.029 |

**标定输出（换算后）**

- `425 / 206280 = 0.00206`
- `6448 / 206280 = 0.03125`

| param | value |
|------|------:|
| gyro_bias_sigma | 0.00206 |
| acc_bias_sigma | 0.006597 |
| gyro_noise_sigma | 0.03125 |
| acc_noise_sigma | 0.04606 |

#### 3) 结果分析

- 白噪声估计值与设定值在数量级上基本一致，趋势可对上。
- 随机游走项误差明显更大，容易出现数量级偏差。
- 当整体增大输入噪声参数时，标定结果也整体增大，趋势一致。
- 陀螺仪单位要统一：数据生成与画图工具可能分别使用 `rad/s` 与 `deg/h`，常见换算系数为 `206280`。

#### 4) 关键代码示例（参数扫描 + 单位换算）

**参数扫描脚本示例（Python）**

```python
import copy

base = {
    "gyro_bias_sigma": 0.00005,
    "acc_bias_sigma": 0.0005,
    "gyro_noise_sigma": 0.015,
    "acc_noise_sigma": 0.019,
}

groups = [
    ("group_1", base),
    ("group_2", {**base, "gyro_bias_sigma": 0.00009, "acc_bias_sigma": 0.0009, "gyro_noise_sigma": 0.02, "acc_noise_sigma": 0.029}),
]

for name, cfg in groups:
    print(f"[INFO] Run simulation for {name} with config: {cfg}")
    # 1) Write cfg to simulator yaml
    # 2) Run imu simulation
    # 3) Run Allan tool
    # 4) Save outputs for comparison
```

**陀螺仪单位换算示例（deg/h -> rad/s）**

```python
DEG_PER_HOUR_TO_RAD_PER_SEC = 1.0 / 206280.0

gyro_bias_deg_h = 225.0
gyro_bias_rad_s = gyro_bias_deg_h * DEG_PER_HOUR_TO_RAD_PER_SEC
print(f"[INFO] gyro bias = {gyro_bias_rad_s:.6f} rad/s")
```

**本项目中的可视化脚本**

```bash
# Generate configured-vs-estimated parameter comparison figure
python ch2_imu/hw/scripts/plot_hw1_param_comparison_svg.py

# Optional: compare Allan curves from two output files
python ch2_imu/hw/scripts/plot_allan_curve_compare.py \
  --curve-a <group1_curve.txt> \
  --curve-b <group2_curve.txt> \
  --label-a group1 \
  --label-b group2 \
  --out ch2_imu/hw/figures/hw1_allan_curve_compare.png
```

---

### Task 2: 中值积分替换欧拉积分

#### 1) 代码完成情况

- 实现文件：`ch2_imu/hw/codes/imu.cpp`
- 关键函数：`IMU::testImu()`
- 已切换为中值积分实现并可通过 `CMake + run_test.sh` 编译运行。

#### 2) 修改要点

- 迭代从 `i = 1` 开始，使用 `i-1` 和 `i` 两帧做中值。
- 角速度使用中值：
  - `w_mid = 0.5 * (w_{i-1} + w_i)`
- 加速度使用前后姿态变换后的均值：
  - `a_mid = 0.5 * (R_k * a_{i-1} + R_{k+1} * a_i) + g`
- 更新顺序：
  - 先由 `w_mid` 更新姿态得到 `Q_{k+1}`
  - 用旧速度更新位置
  - 再更新速度

#### 3) 对比结果（草稿统计）

| method | mean error |
|------|-----------:|
| Euler | 0.03099 |
| Midpoint | 0.02130 |

#### 4) 关键代码示例（中值积分核心片段）

```cpp
for (int i = 1; i < imudata.size(); ++i) {
    const MotionData prev = imudata[i - 1];
    const MotionData curr = imudata[i];

    // 1) Midpoint gyro
    const Eigen::Vector3d gyro_mid = 0.5 * (prev.imu_gyro + curr.imu_gyro);
    const Eigen::Vector3d dtheta_half = gyro_mid * dt / 2.0;

    Eigen::Quaterniond dq;
    dq.w() = 1.0;
    dq.x() = dtheta_half.x();
    dq.y() = dtheta_half.y();
    dq.z() = dtheta_half.z();
    dq.normalize();

    // 2) Midpoint acceleration in world frame
    const Eigen::Vector3d acc_w0 = Qwb * prev.imu_acc + gw;
    const Eigen::Quaterniond Qwb_next = (Qwb * dq).normalized();
    const Eigen::Vector3d acc_w1 = Qwb_next * curr.imu_acc + gw;
    const Eigen::Vector3d acc_w_mid = 0.5 * (acc_w0 + acc_w1);

    // 3) State update
    Pwb = Pwb + Vw * dt + 0.5 * dt * dt * acc_w_mid;
    Vw = Vw + acc_w_mid * dt;
    Qwb = Qwb_next;
}
```

#### 5) 结论

- 不论轨迹观测还是均值误差，中值积分都优于欧拉积分。
- 中值积分能更好地逼近时间步内的连续变化，降低离散化误差。

---

## VIO-hw2 提升作业（选做）

### 论文

**Spline Fusion: A continuous-time representation for visual-inertial fusion with application to rolling shutter cameras**  
BMVC 2013, Steven Lovegrove

### 核心总结

- 欧拉/中值积分本质仍是离散近似，连续时间表示可在时间轴上更自然地融合视觉与惯性。
- B-spline 将离散控制点变成连续轨迹，支持任意时刻位姿查询。
- 对 rolling shutter 相机更友好，因为每一行曝光时间不同，连续轨迹可以逐行建模。
- 优化目标联合视觉重投影误差与 IMU 误差，并通过信息矩阵进行加权。

更多整理见：`ch2_imu/hw/hw3_spline_fusion_notes.md`
