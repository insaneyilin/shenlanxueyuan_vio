# 从零开始手写 VIO 第一讲：概述与课程介绍

---

## 目录

1. 课程内容与提要
2. VIO 概述
3. 预备知识回顾
4. 习题

---

## 1. 课程内容与提要

### 课程定位

本课程专注于**视觉 + IMU 融合定位**的基础理论和实现，作为视觉 SLAM 的进阶课程。

在本课程中，你将学习到的重点内容有：
- IMU 的工作原理和噪声方程
- 视觉与 IMU 紧耦合的基础理论
- 从零开始实现 VIO 紧耦合优化器（仅基于 Eigen）

相比视觉 SLAM 基础课程，本次课程更加注重 IMU 融合的理论推导与实现。

### 预备知识

- **数学：** 线性代数、微积分、概率论
- **编程：** Linux、C++、OpenCV
- **英语：** 文献阅读
- **专业知识：** 2D/3D 计算机视觉、图像处理

---

## 2. VIO 概述

### 2.1 什么是 VIO？

**VIO（Visual-Inertial Odometry）：** 以视觉与 IMU 融合实现里程计。

**IMU（Inertial Measurement Unit），惯性测量单元：**
- 典型 6 轴 IMU 以较高频率（≥ 100Hz）返回被测量物体的角速度与加速度
- 受自身温度、零偏、振动等因素干扰，积分得到的平移和旋转容易漂移

**视觉（Visual Odometry）：**
- 以图像形式记录数据，频率较低（15–60Hz 居多）
- 通过图像特征点或像素推断相机运动

六自由度 IMU 本身由一个**陀螺仪**和一个**加速度计**组成，分别测量自身的角速度和加速度。

手机等电子产品多使用价格低廉的 MEMS IMU（如 MPU 6050），自动驾驶类则多使用几万元的 IMU（如 Apollo 中使用的 Novatel SPAN-IGM-A1）

### 2.2 IMU 与视觉定位方案的对比

| 方案 | 优势 | 劣势 |
|------|------|------|
| **IMU** | 快速响应；不受成像质量影响；角速度普遍比较准确；可估计绝对尺度 | 存在零偏；低精度 IMU 积分位姿发散；高精度价格昂贵 |
| **视觉** | 不产生漂移；直接测量旋转与平移 | 受图像遮挡、运动物体干扰；单目视觉无法测量尺度；单目纯旋转运动无法估计；快速运动时易丢失 |

整体上，视觉和 IMU 定位方案存在一定**互补性质**：
- IMU 适合计算**短时间、快速**的运动；
- 视觉适合计算**长时间、慢速**的运动。

同时，可利用视觉定位信息来估计 IMU 的零偏，减少 IMU 由零偏导致的发散和累积误差；反之，IMU 可以为视觉提供快速运动时的定位。

### 2.3 IMU 数据与多种定位方案的融合

- **自动驾驶**中通常用 IMU + GPS / 差分 GPS / RTK 的融合定位方案，形成 GNSS-INS 组合导航系统，达到厘米级定位精度；
- **头戴式 AR/VR 头盔**则多使用视觉 + IMU 的 VIO 定位系统，形成高帧率定位方案。

### 2.4 融合方案分类

#### 松耦合（Loose Coupling）

将 IMU 定位与视觉/GNSS 的位姿直接进行融合，融合过程对二者本身不产生影响，作为后处理方式输出。典型方案为**卡尔曼滤波器**。

#### 紧耦合（Tight Coupling）

融合过程本身会影响视觉和 IMU 中的参数（如 IMU 的零偏和视觉的尺度）。典型方案为 **MSCKF** 和**非线性优化**。

### 2.5 为什么要使用紧耦合？

- 单纯凭（单目）视觉或 IMU 都不具备估计 Pose 的能力：视觉存在尺度不确定性、IMU 存在零偏导致漂移；
- 松耦合中，视觉内部 BA 没有 IMU 的信息，在整体层面来看不是最优的；
- 紧耦合可以一次性建模所有的运动和测量信息，更容易达到最优。

### 2.6 本课程要探讨的问题

1. IMU 的测量数据表达了系统的什么状态，受哪些噪声影响？
2. 如何建立一个带有 IMU 测量信息和视觉特征点信息的非线性优化问题并进行求解？
3. 该问题随着时间将发生怎样的演变？

---

## 3. 预备知识回顾

### 3.1 数学符号约定

- 普通变量：$a, b, c$
- 矩阵和向量：$\mathbf{A}, \mathbf{B}, \mathbf{v}$
- 集合：$\mathbb{R}, \mathbb{Z}$
- 特殊集合：$\mathcal{F}, \mathcal{G}$
- 希腊字母和向量：$\alpha, \boldsymbol{\alpha}$
- 李代数：$so(3), se(3)$

### 3.2 三维刚体运动

我们通常在机器人/车辆上定义各种坐标系，如：
- 世界坐标系 $W$
- IMU 坐标系 $I$
- 相机坐标系 $C$

坐标系之间变换关系由一个 $SE(3)$ 给出。如 $I$ 到 $W$ 系的变换矩阵为 $T_{WI}$：

$$
T_{WI} = \begin{bmatrix} R_{WI} & t_{WI} \\ \mathbf{0}^\top & 1 \end{bmatrix} \in \mathbb{R}^{4 \times 4}
$$

- $R_{WI}$ 为 $3 \times 3$ 的旋转矩阵，$t_{WI}$ 为平移向量。
- $T_{WI}$ 右乘一个 $I$ 系下（齐次）坐标，将得到该点 $W$ 系下坐标。

### 3.3 坐标系约定

- 当某个量表达坐标系的转换关系时，写在右下脚标，例如 $T_{WB}$。
- 当表达矢量在某坐标系中取的坐标时，写在右上角标，如 $\mathbf{v}^W$ 表达速度矢量在 World 系坐标。
- $I$ 系也称为 Body 系。
- 定义明确时，有时会省略该脚标，我们会直接谈论 $R, t$ 这样的量。
- 不刻意区分齐次和非齐次坐标，因为在程序中可以自动完成转换，且无歧义。
- 默认以 $T_{WI}$ 表达并存储 IMU 的定位信息，而不是 $T_{IW}$。二者实际互为逆，存储哪一类区别不大，视习惯而定。
- 同理，$T_{WI}$ 的平移部分可直接视作 IMU 在世界中的坐标，从而进行绘图或可视化操作。

### 3.4 四元数

旋转矩阵 $R$ 亦可用四元数 $q$ 描述。

四元数 $q$ 有一个实部和三个虚部。我们把实部写在前：

$$
q = [q_0, q_1, q_2, q_3]^\top \quad \text{或} \quad q = [w, x, y, z]^\top
$$

其中 $q_0$ 为实部，$[q_1, q_2, q_3]^\top$ 为虚部。因为实部为标量，虚部为矢量，所以也可记为：

$$
q = [s, \mathbf{v}]^\top
$$

其中 $s$ 为标量，$\mathbf{v}$ 为虚部的矢量。

四元数之间可以进行乘法运算：

$$
q_a \otimes q_b = [w_a w_b - x_a x_b - y_a y_b - z_a z_b, \; (w_a x_b + x_a w_b + y_a z_b - z_a y_b)\mathbf{i} + (w_a y_b - x_a z_b + y_a w_b + z_a x_b)\mathbf{j} + (w_a z_b + x_a y_b - y_a x_b + z_a w_b)\mathbf{k}]^\top
$$

或：

$$
q_a \otimes q_b = \left[ s_a s_b - \mathbf{v}_a^\top \mathbf{v}_b, \; s_a \mathbf{v}_b + s_b \mathbf{v}_a + \mathbf{v}_a \times \mathbf{v}_b \right]^\top
$$

此外，四元数可类似复数，定义加减、模长、逆、共轭等运算，不一一展开。

单位四元数可表达任意三维旋转，且无奇异性。

**四元数和角轴的转换关系：** 设角轴为 $\boldsymbol{\omega}$ 和 $\theta$，那么它对应的四元数为：

$$
q = \left[ \cos\frac{\theta}{2}, \; \boldsymbol{\omega} \sin\frac{\theta}{2} \right]^\top
$$

利用此性质可推导四元数求导。

### 3.5 四元数时间导数

设初始旋转为 $q = [s, \mathbf{v}]$，然后，发生了角轴为 $\boldsymbol{\omega}, \theta$ 的旋转（右乘，对应四元数记作 $\Delta q$），那么 $q$ 相对该旋转的导数为：

$$
\lim_{\theta \to 0} \frac{q \otimes \Delta q - q}{\theta} = \lim_{\theta \to 0} \frac{\left[ s\cos\frac{\theta}{2} - \mathbf{v}^\top \boldsymbol{\omega}\sin\frac{\theta}{2}, \; s\boldsymbol{\omega}\sin\frac{\theta}{2} + \cos\frac{\theta}{2}\mathbf{v} + \mathbf{v} \times \boldsymbol{\omega}\sin\frac{\theta}{2} \right]^\top - [s, \mathbf{v}]^\top}{\theta}
$$

$$
= \lim_{\theta \to 0} \frac{\left[ s(\cos\frac{\theta}{2}-1) - \mathbf{v}^\top \boldsymbol{\omega}\sin\frac{\theta}{2}, \; s\boldsymbol{\omega}\sin\frac{\theta}{2} + (\cos\frac{\theta}{2}-1)\mathbf{v} + \mathbf{v} \times \boldsymbol{\omega}\sin\frac{\theta}{2} \right]^\top}{\theta}
$$

$$
= \left[ -\frac{1}{2}\mathbf{v}^\top \boldsymbol{\omega}, \; \frac{1}{2}s\boldsymbol{\omega} + \frac{1}{2}\mathbf{v} \times \boldsymbol{\omega} \right]^\top = q \otimes \left[ 0, \frac{1}{2}\boldsymbol{\omega} \right]^\top
$$

因此，若角速度为 $\boldsymbol{\omega}$，那么旋转的时间导数即为：

$$
\dot{q} = q \otimes \left[ 0, \frac{1}{2}\boldsymbol{\omega} \right]^\top \tag{8}
$$

### 3.6 旋转矩阵的时间导数（泊松公式）

除了利用四元数求导，亦可利用李代数进行旋转求导。

使用旋转矩阵 $R$ 时，角速度为 $\boldsymbol{\omega}$，那么 $R$ 相对于时间的导数可写作：

$$
\dot{R} = R \boldsymbol{\omega}^\wedge \tag{9}
$$

该式被称为**泊松公式（Poisson's equation）**，其中 $\wedge$ 为反对称矩阵算子：

$$
\boldsymbol{\omega}^\wedge = \begin{bmatrix} 0 & -\omega_3 & \omega_2 \\ \omega_3 & 0 & -\omega_1 \\ -\omega_2 & \omega_1 & 0 \end{bmatrix}
$$

在本课程中亦记作：$\boldsymbol{\omega}^\times$，表达含义相同。

### 3.7 $so(3)$ 导数

在优化带有旋转的函数时，通常计算一个增量 $\boldsymbol{\phi} \in so(3)$，然后用它更新当前估计值：

$$
R \leftarrow R \exp(\boldsymbol{\phi}^\wedge)
$$

其中 $\exp$ 为 $so(3)$ 至 $SO(3)$ 上的指数映射。

本课程习惯为**右乘**，实际当中左右乘等价，仅为习惯上的差别。

**注：**
1. 不同的 $R$ 函数，具体的导数形式也不同。
2. 在程序中，不必区分 $R$ 是以矩阵存储或是以四元数存储，只需按照该式更新即可。

### 3.8 常见雅可比推导

#### 旋转点的左扰动雅可比

$$
\frac{\partial (R\mathbf{p})}{\partial \boldsymbol{\phi}} = \lim_{\boldsymbol{\phi} \to 0} \frac{\exp(\boldsymbol{\phi}^\wedge)\exp(\boldsymbol{\phi}^\wedge)\mathbf{p} - \exp(\boldsymbol{\phi}^\wedge)\mathbf{p}}{\boldsymbol{\phi}}
$$

$$
= \lim_{\boldsymbol{\phi} \to 0} \frac{(I + \boldsymbol{\phi}^\wedge)\exp(\boldsymbol{\phi}^\wedge)\mathbf{p} - \exp(\boldsymbol{\phi}^\wedge)\mathbf{p}}{\boldsymbol{\phi}} = \lim_{\boldsymbol{\phi} \to 0} \frac{\boldsymbol{\phi}^\wedge R\mathbf{p}}{\boldsymbol{\phi}}
$$

$$
= \lim_{\boldsymbol{\phi} \to 0} \frac{-(R\mathbf{p})^\wedge \boldsymbol{\phi}}{\boldsymbol{\phi}} = -(R\mathbf{p})^\wedge \tag{12}
$$

#### 旋转点的右扰动雅可比

$$
\frac{\partial (R\mathbf{p})}{\partial \boldsymbol{\phi}} = \lim_{\boldsymbol{\phi} \to 0} \frac{R\exp(\boldsymbol{\phi}^\wedge)\mathbf{p} - R\mathbf{p}}{\boldsymbol{\phi}}
$$

$$
= \lim_{\boldsymbol{\phi} \to 0} \frac{R(I + \boldsymbol{\phi}^\wedge)\mathbf{p} - R\mathbf{p}}{\boldsymbol{\phi}} = \lim_{\boldsymbol{\phi} \to 0} \frac{R\boldsymbol{\phi}^\wedge\mathbf{p}}{\boldsymbol{\phi}}
$$

$$
= \lim_{\boldsymbol{\phi} \to 0} \frac{-(R\mathbf{p})^\wedge \boldsymbol{\phi}}{\boldsymbol{\phi}} = -(R\mathbf{p})^\wedge \tag{13}
$$

#### 旋转连乘的雅可比（对 $R_2$ 求导）

$$
\frac{d \ln(R_1 R_2)^\vee}{dR_2} = \lim_{\boldsymbol{\phi} \to 0} \frac{\ln(R_1 R_2 \exp(\boldsymbol{\phi}^\wedge))^\vee - \ln(R_1 R_2)^\vee}{\boldsymbol{\phi}}
$$

利用 BCH 公式的线性近似：

$$
\ln(R \exp(\boldsymbol{\phi}^\wedge))^\vee = \ln(R)^\vee + J_r^{-1}(\ln(R)^\vee) \boldsymbol{\phi}
$$

因此：

$$
= \lim_{\boldsymbol{\phi} \to 0} \frac{\ln(R_1 R_2)^\vee + J_r^{-1}(\ln(R_1 R_2)^\vee)\boldsymbol{\phi} - \ln(R_1 R_2)^\vee}{\boldsymbol{\phi}} = J_r^{-1}(\ln(R_1 R_2)^\vee)
$$

其中 $J_r^{-1}$ 为 $SO(3)$ 上的右雅可比：

$$
J_r^{-1}(\theta \boldsymbol{\omega}) = \frac{\theta}{2}\cot\frac{\theta}{2} I + \left(1 - \frac{\theta}{2}\cot\frac{\theta}{2}\right)\boldsymbol{\omega}\boldsymbol{\omega}^\top + \frac{\theta}{2}\boldsymbol{\omega}^\wedge \tag{16}
$$

#### 旋转连乘的雅可比（对 $R_1$ 求导）

$$
\frac{d \ln(R_1 R_2)^\vee}{dR_1} = \lim_{\boldsymbol{\phi} \to 0} \frac{\ln(R_1 \exp(\boldsymbol{\phi}^\wedge) R_2)^\vee - \ln(R_1 R_2)^\vee}{\boldsymbol{\phi}}
$$

利用 $SO(3)$ 的伴随性质：

$$
R^\top \exp(\boldsymbol{\phi}^\wedge) R = \exp((R^\top \boldsymbol{\phi})^\wedge)
$$

因此：

$$
= \lim_{\boldsymbol{\phi} \to 0} \frac{\ln(R_1 R_2 \exp((R_2^\top \boldsymbol{\phi})^\wedge))^\vee - \ln(R_1 R_2)^\vee}{\boldsymbol{\phi}} = J_r^{-1}(\ln(R_1 R_2)^\vee) R_2^\top \tag{18}
$$

### 3.9 关于 $SE(3)$ 的说明

由于 $SE(3)$ 李代数性质复杂，在 VIO 中，我们通常使用 **$SO(3) + \mathbf{t}$** 的形式表达旋转和平移。对平移部分使用矢量更新而非 $SE(3)$ 上的更新。
