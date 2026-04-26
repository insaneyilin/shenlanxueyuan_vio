# ch6 Homework Solution

## 1. 作业目标

本次作业分为两部分：

1. 理论部分：证明线性三角化问题
   $$
   \min_{\|p\|=1}\|Dp\|^2
   $$
   的最优解是最小奇异值对应的右奇异向量。
2. 代码部分：补全多视角线性三角化实现，并验证估计点与真值接近。

---

## 2. 基础作业：SVD 最优性证明

考虑矩阵 $D$ 的奇异值分解：
$$
D = U \Sigma V^\top,\quad \Sigma=\text{diag}(\sigma_1,\sigma_2,\sigma_3,\sigma_4),\quad \sigma_1\ge\cdots\ge\sigma_4\ge0
$$

令
$$
p = V y,\quad \|p\|=1 \Rightarrow \|y\|=1
$$
则目标函数变为：
$$
\|Dp\|^2 = \|U\Sigma V^\top V y\|^2 = \|\Sigma y\|^2
= \sum_{i=1}^4 \sigma_i^2 y_i^2
$$

因为 $\sum_i y_i^2 = 1$，该加权和的最小值在全部权重压到最小系数 $\sigma_4^2$ 时取得，即：
$$
y^\* = [0,0,0,1]^\top,\quad \min \|Dp\|^2 = \sigma_4^2
$$

对应回原变量：
$$
p^\* = V y^\* = v_4
$$
即 $p^\*$ 为最小奇异值 $\sigma_4$ 对应的右奇异向量。

另外，由
$$
D^\top D = V\Sigma^2 V^\top
$$
可知 $v_4$ 也是 $D^\top D$ 最小特征值 $\sigma_4^2$ 对应特征向量。

---

## 3. 提升作业：代码实现

修改文件：`ch6_visual_frontend/hw/codes/triangulate.cpp`

### 3.1 实现思路

1. 生成 10 帧相机位姿（1/4 圆弧轨迹）；
2. 固定随机种子生成一个世界点 $P_w$；
3. 从第 3 帧开始，计算每帧归一化观测 $(u, v)$；
4. 对每帧构造投影矩阵 $P=[R_{cw}\ |\ t_{cw}]$，并写入线性方程：
   $$
   uP_3^\top-P_1^\top=0,\quad vP_3^\top-P_2^\top=0
   $$
5. 堆叠得到矩阵 $D\in\mathbb{R}^{2m\times4}$，对 $D$ 做 SVD；
6. 取 `V` 最后一列为齐次解，反齐次化得到三维点估计 `P_est`。

### 3.2 代码结构优化

为提高可读性和可复现性，做了以下重构：

- 拆分函数：`BuildCameraTrajectory`、`SampleWorldPoint`、`ProjectPointToAllObservations`、`TriangulateFromNormalizedObservations`
- 统一常量：`kPoseNums`、`kStartFrameId`、`kRadius`
- 固定随机种子：`std::default_random_engine generator(42)`
- 输出误差范数：`Error norm`

---

## 4. 构建与运行

新增文件：

- `ch6_visual_frontend/hw/codes/CMakeLists.txt`
- `ch6_visual_frontend/hw/scripts/run_hw6_triangulation.sh`

一键运行命令：

```bash
cd ch6_visual_frontend/hw/scripts
./run_hw6_triangulation.sh
```

脚本会自动：

1. CMake configure
2. CMake build
3. 执行 `triangulate`
4. 保存日志到 `ch6_visual_frontend/hw/results/triangulation_output.txt`

---

## 5. 实际运行结果

结果文件：`ch6_visual_frontend/hw/results/triangulation_output.txt`

```text
Ground truth:  0.570903 -0.418611   9.93394
Estimated:     0.570903 -0.418611   9.93394
Error norm:   1.9767e-15
```

结论：估计值与真值几乎重合，误差接近机器精度，说明三角化实现正确。

---

## 6. 本次提交文件

- `ch6_visual_frontend/hw/README.md`
- `ch6_visual_frontend/hw/Solution.md`
- `ch6_visual_frontend/hw/codes/triangulate.cpp`
- `ch6_visual_frontend/hw/codes/CMakeLists.txt`
- `ch6_visual_frontend/hw/scripts/run_hw6_triangulation.sh`
- `ch6_visual_frontend/hw/results/triangulation_output.txt`
