# 第2讲 IMU传感器

## 目录

1. 旋转运动学
2. IMU测量模型及运动模型
   - MEMS加速度计工作原理
   - MEMS陀螺工作原理
3. IMU误差模型
   - 确定性误差
   - 确定性误差的标定
   - 随机误差
   - IMU数学模型
4. 运动模型离散时间处理
   - 欧拉法
   - 中值法
5. IMU数据仿真

---

## 第1节 旋转运动学

### 1.1 线速度与角速度

粒子在坐标系中 $z=h$ 的平面做圆周运动，坐标为：
$$\mathbf{r} = (a\cos\theta, a\sin\theta, h)^\top$$

对坐标求导得：
$$\dot{\mathbf{r}} = (-a\dot{\theta}\sin\theta, a\dot{\theta}\cos\theta, 0)^\top$$

$$= \begin{bmatrix} 0 & -\dot{\theta} & 0 \\ \dot{\theta} & 0 & 0 \\ 0 & 0 & 0 \end{bmatrix} \begin{bmatrix} a\cos\theta \\ a\sin\theta \\ h \end{bmatrix} = \boldsymbol{\omega} \times \mathbf{r}$$

其中 $\boldsymbol{\omega} = \dot{\theta}\mathbf{z}$，$|\dot{\theta}|$ 是角速度大小。

对(1)求取模，得：
$$|\dot{\mathbf{r}}| = |\boldsymbol{\omega}||\mathbf{r}|\sin\phi = a|\dot{\theta}|$$

---

### 1.2 旋转坐标系下的运动学

质量块在body坐标系下的坐标为：
$$\mathbf{r}_B = (x_1, x_2, x_3)^\top$$

旋转到惯性系下有：
$$\mathbf{r}_I(t) = x_1(t)\mathbf{i} + x_2(t)\mathbf{j} + x_3(t)\mathbf{k} = \mathbf{R}_{IB}\mathbf{r}_B$$

简写为：$\mathbf{r}_I = x_i\mathbf{e}_i$，对时间求导有：
$$\dot{\mathbf{r}}_I = \mathbf{R}_{IB}\dot{\mathbf{r}}_B + \dot{\mathbf{R}}_{IB}\mathbf{r}_B$$
$$= \mathbf{R}_{IB}\dot{\mathbf{r}}_B + [\mathbf{R}_{IB}\boldsymbol{\omega}_b]_\times\mathbf{r}_I$$
$$= \mathbf{R}_{IB}\mathbf{v}_B + \boldsymbol{\omega} \times \mathbf{r}_I$$

$$\mathbf{v}_I \equiv \mathbf{R}_{IB}\mathbf{v}_B + \boldsymbol{\omega} \times \mathbf{r}_I \Leftrightarrow \mathbf{R}_{IB}\mathbf{v}_B \equiv \mathbf{v}_I - \boldsymbol{\omega} \times \mathbf{r}_I \quad (2)$$

其中 $\boldsymbol{\omega} = \mathbf{R}_{IB}\boldsymbol{\omega}_b$，表示body坐标系的角速度在I系下的表示。

**补充：**
$$\dot{\mathbf{R}}_{IB}\mathbf{r}_B = \lim_{\Delta t \to 0} \frac{\mathbf{R}_{IB}\exp([\boldsymbol{\omega}_{BB'} \Delta t]^\wedge)\mathbf{r}_B - \mathbf{R}_{IB}\mathbf{r}_B}{\Delta t}$$
$$\approx \mathbf{R}_{IB}[\boldsymbol{\omega}_{BB'}]_\times\mathbf{r}_B = [\mathbf{R}_{IB}\boldsymbol{\omega}_{BB'}]_\times\mathbf{R}_{IB}\mathbf{r}_B = \boldsymbol{\omega} \times \mathbf{r}_I \quad (3)$$

对速度求导得到：
$$\ddot{\mathbf{r}} = \mathbf{R}_{IB}\dot{\mathbf{v}}_B + \dot{\mathbf{R}}_{IB}\mathbf{v}_B + \boldsymbol{\omega} \times \dot{\mathbf{r}}_I + [\dot{\mathbf{R}}_{IB}\boldsymbol{\omega}_b + \mathbf{R}_{IB}\dot{\boldsymbol{\omega}}_b] \times \mathbf{r}_I$$
$$= \mathbf{R}_{IB}\mathbf{a}_B + 2\boldsymbol{\omega} \times \mathbf{v} + \boldsymbol{\omega} \times (\boldsymbol{\omega} \times \mathbf{r}_I) + \dot{\boldsymbol{\omega}} \times \mathbf{r}_I \quad (4)$$

$$\Rightarrow \mathbf{a} = \mathbf{a}_I - \underbrace{2\boldsymbol{\omega} \times \mathbf{v}}_{\text{科氏力}} - \underbrace{\dot{\boldsymbol{\omega}} \times \mathbf{r}_I}_{\text{欧拉力}} - \underbrace{\boldsymbol{\omega} \times (\boldsymbol{\omega} \times \mathbf{r}_I)}_{\text{离心力}}$$

其中，$\mathbf{v} = \mathbf{R}_{IB}\mathbf{v}_B$，$\mathbf{a} = \mathbf{R}_{IB}\mathbf{a}_B$，表示物体在body下的速度或加速度在I系下的表示。

> 在旋转坐标系下观察，运动的物体（运动方向和旋转轴不为同一个轴时）会受到科氏力的作用。

---

### 1.3 定义清楚问题

咦，我们这是要干嘛呢？

惯性坐标系，机器人坐标系，机器人位移和姿态，机器人角速度，加速度...

---

## 第2节 IMU测量模型及运动模型

### 2.1 MEMS加速度计工作原理

**测量原理**可以用一个简单的质量块 + 弹簧 + 指示计来表示。

加速度计测量值 $a_m$ 为弹簧拉力对应的加速度：
$$a_m = \frac{f}{m} = a - g \quad (5)$$

其中 $f$ 为弹簧拉力，$a$ 为物体在惯性系下的加速度，$g$ 为重力加速度。

MEMS加速度计利用**电容**或者**电阻桥**等原理来测量 $a_m$。

---

**加速度计测量原理**

- **东北天坐标系 (ENU)**：
  $$\mathbf{g} = (0, 0, -9.81)^\top$$

- 假设IMU坐标系就是ENU坐标系，$\mathbf{R}_{IB} = \mathbf{I}$：
  - **静止时**有 $a=0$，$a_m = -g$
  - **$a=g$** 时 $a_m = 0$
  - **自由落体时**有 $a=g$，$a_m = 0$

---

### 2.2 MEMS陀螺工作原理

**陀螺仪测量原理**

- 陀螺仪主要用来测量物体的旋转角速度，按测量原理分有**振动陀螺**、**光纤陀螺**等。
- 低端MEMS陀螺上一般采用**振动陀螺原理**，通过测量**Coriolis force（科氏力）**来间接得到角速度。

---

**陀螺工作原理**

- 在旋转坐标系中，运动的物体受到科氏力作用
- **MEMS陀螺仪**：一个主动运动轴 + 一个敏感轴

---

**音叉振动陀螺**

- 叉子的中间为旋转轴，叉子左右两个质量块，做方向相反的正弦运动，质量块受到的科氏力方向相反。
- 但是为啥要用这么做呢？一个质量块不行么？

---

**思考**

**陀螺仪的G-sensitivity**

实际上，两个质量块不可能完全一致，也就是说陀螺仪的测量可能会受到外部加速度的影响，即常称的 **G-sensitivity**。

> **疑问**：诶，加速度计不需要考虑科氏力的影响吗？

---

## 第3节 IMU误差模型

### 3.1 IMU误差分类

- 加速度计和陀螺仪的误差可以分为：**确定性误差**，**随机误差**。
- **确定性误差**可以事先标定确定，包括：bias, scale ...
- **随机误差**通常假设噪声服从高斯分布，包括：高斯白噪声，bias随机游走...

---

### 3.2 确定性误差

**Bias**

理论上，当没有外部作用时，IMU传感器的输出应该为0。但是，实际数据存在一个偏置 $b$。

加速度计bias对位姿估计的影响：
$$v_{err} = b_a t, \quad p_{err} = \frac{1}{2}b_a t^2$$

**Scale**

scale可以看成是实际数值和传感器输出值之间的比值。

---

**Nonorthogonality/Misalignment Errors**

多轴IMU传感器制作的时候，由于制作工艺的问题，会使得xyz轴可能不垂直。

**scale + Misalignment：**
$$\begin{bmatrix} l_{ax} \\ l_{ay} \\ l_{az} \end{bmatrix} = \begin{bmatrix} s_{xx} & m_{xy} & m_{xz} \\ m_{yx} & s_{yy} & m_{yz} \\ m_{zx} & m_{zy} & s_{zz} \end{bmatrix} \begin{bmatrix} a_x \\ a_y \\ a_z \end{bmatrix}$$

---

**其他确定性误差**

- Run-to-Run Bias/Scale Factor
- In Run (Stability) Bias/Scale Factor
- Temperature-Dependent Bias/Scale Factor
- ...

---

### 3.3 确定性误差的标定

#### 六面法标定加速度 bias 和 scale factor

六面法是指将加速度计的3个轴分别朝上或者朝下水平放置一段时间，采集6个面的数据完成标定。

如果各个轴都是正交的，那很容易得到bias和scale：

$$b = \frac{l_{up} + l_{down}}{2}, \quad s = \frac{l_{up} - l_{down}}{2 \cdot g} \quad (6)$$

其中，$l$ 为加速度计某个轴的测量值，$g$ 为当地的重力加速度。

---

考虑轴间误差的时候，实际加速度和测量值之间的关系为：
$$\begin{bmatrix} l_{ax} \\ l_{ay} \\ l_{az} \end{bmatrix} = \begin{bmatrix} s_{xx} & m_{xy} & m_{xz} \\ m_{yx} & s_{yy} & m_{yz} \\ m_{zx} & m_{zy} & s_{zz} \end{bmatrix} \begin{bmatrix} a_x \\ a_y \\ a_z \end{bmatrix} + \begin{bmatrix} b_{ax} \\ b_{ay} \\ b_{az} \end{bmatrix} \quad (7)$$

水平静止放置6面的时候，加速度的理论值为：
$$\mathbf{a}_1 = \begin{bmatrix} g \\ 0 \\ 0 \end{bmatrix}, \mathbf{a}_2 = \begin{bmatrix} -g \\ 0 \\ 0 \end{bmatrix}, \mathbf{a}_3 = \begin{bmatrix} 0 \\ g \\ 0 \end{bmatrix}, \mathbf{a}_4 = \begin{bmatrix} 0 \\ -g \\ 0 \end{bmatrix}, \mathbf{a}_5 = \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix}, \mathbf{a}_6 = \begin{bmatrix} 0 \\ 0 \\ -g \end{bmatrix}$$

对应的测量值矩阵 $\mathbf{L}$：
$$\mathbf{L} = \begin{bmatrix} \mathbf{l}_1 & \mathbf{l}_2 & \mathbf{l}_3 & \mathbf{l}_4 & \mathbf{l}_5 & \mathbf{l}_6 \end{bmatrix}$$

利用最小二乘就能够把12个变量求出来。

---

#### 六面法标定陀螺仪

六面法标定陀螺仪 bias 和 scale factor。和加速度计六面法不同的是，陀螺仪的真实值由高精度转台提供，这里的6面是指各个轴顺时针和逆时针旋转。

---

#### 温度相关的参数标定

**标定方法**

- **目的**：这个标定的主要目的是对传感器估计的bias和scale进行温度补偿，获取不同温度时bias和scale的值，绘制成曲线。

**两种标定方法**：
- **soak method**：控制恒温室的温度值，然后读取传感器数值进行标定。
- **ramp method**：记录一段时间内线性升温和降温时传感器的数据来进行标定。

---

### 3.4 随机误差

**高斯白噪声**

IMU数据连续时间上受到一个均值为0，方差为 $\sigma$，各时刻之间相互独立的高斯过程 $n(t)$：

$$E[n(t)] \equiv 0$$
$$E[n(t_1)n(t_2)] = \sigma^2\delta(t_1 - t_2) \quad (8)$$

其中 $\delta(\cdot)$ 表示狄拉克函数。

---

实际上，IMU传感器获取的数据为**离散采样**，离散和连续高斯白噪声的方差之间存在如下转换关系：

$$n_d[k] \triangleq n(t_0 + \Delta t) \simeq \frac{1}{\Delta t}\int_{t_0}^{t_0+\Delta t} n(\tau)d\tau$$

$$E[n_d[k]^2] = E\left[\frac{1}{\Delta t^2}\int_{t_0}^{t_0+\Delta t}\int_{t_0}^{t_0+\Delta t} n(\tau)n(t)d\tau dt\right]$$
$$= E\left[\frac{\sigma^2}{\Delta t^2}\int_{t_0}^{t_0+\Delta t}\int_{t_0}^{t_0+\Delta t} \delta(t-\tau)d\tau dt\right] = E\left[\frac{\sigma^2}{\Delta t}\right] \quad (9)$$

---

即：
$$n_d[k] = \sigma_d w[k], \quad w[k] \sim \mathcal{N}(0, 1)$$

其中：
$$\sigma_d = \sigma \sqrt{\frac{1}{\Delta t}} \quad (10)$$

也就是说高斯白噪声的连续时间到离散时间之间差一个 $\sqrt{\frac{1}{\Delta t}}$，$\Delta t$ 是传感器的采样时间。 $\quad (11)$

---

**Bias随机游走**

通常用**维纳过程（Wiener process）**来建模bias随时间连续变化的过程，离散时间下称之为**随机游走**。

$$\dot{b}(t) = n(t) = \sigma_b w(t) \quad (12)$$

其中 $w$ 是方差为1的白噪声。

---

同样，离散和连续之间的转换：

$$b_d[k] \triangleq b(t_0) + \int_{t_0}^{t_0+\Delta t} n(t)dt$$

$$E[(b_d[k] - b_d[k-1])^2] = E\left[\int_{t_0}^{t_0+\Delta t}\int_{t_0}^{t_0+\Delta t} n(t)n(\tau)d\tau dt\right]$$
$$= E\left[\sigma_b^2 \int_{t_0}^{t_0+\Delta t}\int_{t_0}^{t_0+\Delta t} \delta(t-\tau)d\tau dt\right] = E[\sigma_b^2 \Delta t]$$

即：
$$b_d[k] = b_d[k-1] + \sigma_{bd} w[k] \quad (14)$$

其中：
$$w[k] \sim \mathcal{N}(0, 1)$$
$$\sigma_{bd} = \sigma_b \sqrt{\Delta t} \quad (15)$$

bias随机游走的噪声方差从连续时间到离散之间需要乘以 $\sqrt{\Delta t}$。

---

### 3.5 IMU随机误差的标定

#### Allan方差标定 random walk noise

**Allan方差法**是20世纪60年代由美国国家标准局的David Allan提出的，它是一种基于时域的分析方法。

**具体的流程如下**：
1. 保持传感器绝对静止获取数据。
2. 对数据进行分段，设定时间段的时长。
3. 将传感器数据按照时间段进行平均。
4. 计算方差，绘制艾伦曲线。

---

得到的艾伦曲线如下图所示¹：

> ¹ Allan Variance. "Noise Analysis for Gyroscopes". In: Freescale Semiconductor Document Number: AN5087 Application Note Rev. 0 2 (2015).

---

#### Allan方差的验证——仿真数据

制作一个仿真IMU数据集。设定：
- 加速度的高斯白噪声设定为 0.019
- 陀螺仪的高斯白噪声为 0.015
- 加速度bias的随机游走噪声设定为 $5 \times 10^{-4}$
- 陀螺仪的bias随机游走噪声设定为 $5 \times 10^{-5}$

加速度的艾伦方差曲线如下：

---

### 3.6 IMU数学模型

#### 加速度计数学模型

**加速度计的误差模型**

导航系 $G$ 为东北天，$\mathbf{g}_G = (0, 0, -9.81)^\top$。

理论测量值为：
$$\mathbf{a}_m^B = \mathbf{R}_{BG}(\mathbf{a}_G - \mathbf{g}_G) \quad (16)$$

如果考虑高斯白噪声、bias，以及尺度因子，则为：
$$\mathbf{a}_m^B = \mathbf{S}_a\mathbf{R}_{BG}(\mathbf{a}_G - \mathbf{g}_G) + \mathbf{n}_a + \mathbf{b}_a \quad (17)$$

通常假设尺度因子为单位矩阵。

---

#### 陀螺仪数学模型

**陀螺仪的误差模型**

考虑尺度因子、高斯白噪声，以及bias，陀螺仪的误差模型如下：
$$\boldsymbol{\omega}_m^B = \mathbf{S}_g\boldsymbol{\omega}_B + \mathbf{n}_g + \mathbf{b}_g \quad (18)$$

低端传感器，考虑加速度对陀螺仪的影响，即**g-灵敏度**：
$$\boldsymbol{\omega}_m^B = \mathbf{S}_g\boldsymbol{\omega}_B + \mathbf{s}_{ga}\mathbf{a}_B + \mathbf{n}_g + \mathbf{b}_g \quad (19)$$

陀螺仪受四种噪声的影响分别如下图所示²：

> ² M.A. Shelley. "Monocular visual inertial odometry on a mobile device". In: Master's thesis, Institut für Informatik, TU München, Germany (2014).

---

## 第4节 运动模型离散时间处理

### 4.1 VIO中的IMU模型

忽略scale的影响，只考虑白噪声和bias随机游走：

$$\tilde{\boldsymbol{\omega}}_b = \boldsymbol{\omega}_b + \mathbf{b}_g + \mathbf{n}_g \quad (20)$$
$$\tilde{\mathbf{a}}_b = \mathbf{q}_{bw}(\mathbf{a}_w + \mathbf{g}_w) + \mathbf{b}_a + \mathbf{n}_a \quad (21)$$

上标 $g$ 表示gyro，$a$ 表示acc，$w$ 表示在世界坐标系world，$b$ 表示imu机体坐标系body。IMU的真实值为 $\boldsymbol{\omega}, \mathbf{a}$，测量值为 $\tilde{\boldsymbol{\omega}}, \tilde{\mathbf{a}}$。

**P(ose), V(elocity), Q(uaternion)** 对时间的导数可写成：

$$\dot{\mathbf{p}}_{wb}^t = \mathbf{v}_w^t$$
$$\dot{\mathbf{v}}_w^t = \mathbf{a}_w^t$$
$$\dot{\mathbf{q}}_{wb} = \mathbf{q}_{wb} \otimes \begin{bmatrix} 0 \\ \frac{1}{2}\boldsymbol{\omega}_b^t \end{bmatrix} \quad (22)$$

---

### 4.2 连续时间下IMU运动模型

根据上面的导数关系，可以从第 $i$ 时刻的PVQ，通过对IMU的测量值进行积分，得到第 $j$ 时刻的PVQ：

$$\mathbf{p}_{wb}^j = \mathbf{p}_{wb}^i + \mathbf{v}_w^i \Delta t + \iint_{t \in [i,j]} (\mathbf{q}_{wb}^t \mathbf{a}_b^t - \mathbf{g}_w)\delta t^2$$
$$\mathbf{v}_w^j = \mathbf{v}_w^i + \int_{t \in [i,j]} (\mathbf{q}_{wb}^t \mathbf{a}_b^t - \mathbf{g}_w)\delta t$$
$$\mathbf{q}_{wb}^j = \int_{t \in [i,j]} \mathbf{q}_{wb}^t \otimes \begin{bmatrix} 0 \\ \frac{1}{2}\boldsymbol{\omega}_b^t \end{bmatrix} \delta t \quad (23)$$

---

### 4.3 欧拉法

**运动模型的离散积分——欧拉法**

使用欧拉法，即两个相邻时刻 $k$ 到 $k+1$ 的位姿是用第 $k$ 时刻的测量值 $\mathbf{a}, \boldsymbol{\omega}$ 来计算。

其中：
$$\mathbf{p}_{wb}^{k+1} = \mathbf{p}_{wb}^k + \mathbf{v}_w^k \Delta t + \frac{1}{2}\mathbf{a} \Delta t^2$$
$$\mathbf{v}_w^{k+1} = \mathbf{v}_w^k + \mathbf{a} \Delta t$$
$$\mathbf{q}_{wb}^{k+1} = \mathbf{q}_{wb}^k \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\boldsymbol{\omega} \Delta t \end{bmatrix} \quad (24)$$

其中：
$$\mathbf{a} = \mathbf{q}_{wb}^k (\mathbf{a}_b^k - \mathbf{b}_a^k) - \mathbf{g}_w$$
$$\boldsymbol{\omega} = \boldsymbol{\omega}_b^k - \mathbf{b}_g^k \quad (25)$$

---

### 4.4 中值法

**运动模型的离散积分——中值法**

使用mid-point方法，即两个相邻时刻 $k$ 到 $k+1$ 的位姿是用两个时刻的测量值 $\mathbf{a}, \boldsymbol{\omega}$ 的平均值来计算。

其中：
$$\mathbf{p}_{wb}^{k+1} = \mathbf{p}_{wb}^k + \mathbf{v}_w^k \Delta t + \frac{1}{2}\mathbf{a} \Delta t^2$$
$$\mathbf{v}_w^{k+1} = \mathbf{v}_w^k + \mathbf{a} \Delta t$$
$$\mathbf{q}_{wb}^{k+1} = \mathbf{q}_{wb}^k \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\boldsymbol{\omega} \Delta t \end{bmatrix} \quad (26)$$

其中：
$$\mathbf{a} = \frac{1}{2}\left[\mathbf{q}_{wb}^k(\mathbf{a}_b^k - \mathbf{b}_a^k) - \mathbf{g}_w + \mathbf{q}_{wb}^{k+1}(\mathbf{a}_b^{k+1} - \mathbf{b}_a^k) - \mathbf{g}_w\right]$$
$$\boldsymbol{\omega} = \frac{1}{2}(\boldsymbol{\omega}_b^k - \mathbf{b}_g^k + \boldsymbol{\omega}_b^{k+1} - \mathbf{b}_g^k) \quad (27)$$

---

## 第5节 IMU数据仿真

### 5.1 仿真思路

- **思路1**：指定轨迹方程，求一阶导得到速度、角速度，求二阶导得到加速度。
- **思路2**：已有pose轨迹，不知道方程，利用B-Spline产生IMU数据。

---

### 5.2 旋转基础知识

**旋转积分的几种方式**

- **四元数的形式**：
  $$\mathbf{q}_{wb}' = \mathbf{q}_{wb} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\boldsymbol{\omega} \Delta t \end{bmatrix} \quad (28)$$

- **SO(3)形式**：
  $$\mathbf{R}_{wb}' = \mathbf{R}_{wb}\exp(\boldsymbol{\omega} \cdot \Delta t) \quad (29)$$

- **欧拉角形式**：
  $$\boldsymbol{\theta}_{wb}' = \boldsymbol{\theta}_{wb} + \mathbf{E}_{wb} \cdot \boldsymbol{\omega} \Delta t \quad (30)$$

其中 $\boldsymbol{\theta} = (\psi_{roll}, \theta_{pitch}, \phi_{yaw})^\top$，$\mathbf{E}_{wb}$ 表示将IMU body坐标系下的角速度转换成欧拉角速度。

> a MIT. Kinematics Of Moving Frames. url: https://ocw.mit.edu/courses/mechanical-engineering/2-154-maneuvering-and-control-of-surface-and-underwater-vehicles-13-49-fall-2004/lecture-notes/lec1.pdf (visited on 2004).

---

### 5.3 欧拉角

**问题**：inertial frame下的一个点旋转到body坐标系，用欧拉角如何表示？仿真数据中旋转矩阵用欧拉角来表示很方便。

**Step 1**：绕着惯性坐标系的z轴旋转，得到新的坐标系 $b_1$。
$$\mathbf{x}_b^1 = \begin{bmatrix} \cos\phi & \sin\phi & 0 \\ -\sin\phi & \cos\phi & 0 \\ 0 & 0 & 1 \end{bmatrix} \mathbf{x}_b = \mathbf{R}(\phi)\mathbf{x}_b$$

**Step 2**：绕着新坐标系 $b_1$ 的y轴旋转得到坐标系 $b_2$。
$$\mathbf{x}_b^2 = \begin{bmatrix} \cos\theta & 0 & -\sin\theta \\ 0 & 1 & 0 \\ \sin\theta & 0 & \cos\theta \end{bmatrix} \mathbf{x}_b^1 = \mathbf{R}(\theta)\mathbf{x}_b^1$$

---

**Step 3**：绕着新坐标系 $b_2$ 的x轴旋转得到坐标系 $b_3$，$b_3$ 就是我们的body坐标系。
$$\mathbf{x}_b^3 = \begin{bmatrix} 1 & 0 & 0 \\ 0 & \cos\psi & \sin\psi \\ 0 & -\sin\psi & \cos\psi \end{bmatrix} \mathbf{x}_b^2 = \mathbf{R}(\psi)\mathbf{x}_b^2$$

综合起来，得到：
$$\mathbf{x}_b = \mathbf{R}(\psi)\mathbf{R}(\theta)\mathbf{R}(\phi)\mathbf{x}$$
$$= \begin{bmatrix} c_\theta c_\phi & c_\theta s_\phi & -s_\theta \\ -c_\psi s_\phi + s_\psi s_\theta c_\phi & c_\psi c_\phi + s_\psi s_\theta s_\phi & s_\psi c_\theta \\ s_\psi s_\phi + c_\psi s_\theta c_\phi & -s_\psi c_\phi + c_\psi s_\theta s_\phi & c_\psi c_\theta \end{bmatrix} \mathbf{x}$$
$$= \mathbf{R}(\phi, \theta, \psi)\mathbf{x}$$

---

### 5.4 欧拉角速度和body角速度的转换

**问题**：inertial frame下的欧拉角速度怎么转到body坐标系下呢？

**euler rate to body rate：**
$$\boldsymbol{\omega} = \mathbf{R}(\psi)\mathbf{R}(\theta)\begin{bmatrix} 0 \\ 0 \\ \dot{\psi} \end{bmatrix} + \mathbf{R}(\psi)\begin{bmatrix} 0 \\ \dot{\theta} \\ 0 \end{bmatrix} + \begin{bmatrix} \dot{\phi} \\ 0 \\ 0 \end{bmatrix}$$

$$= \begin{bmatrix} 1 & 0 & -\sin\theta \\ 0 & \cos\psi & \sin\psi\cos\theta \\ 0 & -\sin\psi & \cos\psi\cos\theta \end{bmatrix} \begin{bmatrix} \dot{\phi} \\ \dot{\theta} \\ \dot{\psi} \end{bmatrix} \quad (31)$$

公式(31)取逆就能得到，**body rate to euler rate**的变换：
$$\begin{bmatrix} \dot{\phi} \\ \dot{\theta} \\ \dot{\psi} \end{bmatrix} = \begin{bmatrix} 1 & \sin\psi\tan\theta & \cos\psi\tan\theta \\ 0 & \cos\psi & -\sin\psi \\ 0 & \sin\psi/\cos\theta & \cos\psi/\cos\theta \end{bmatrix} \vec{\boldsymbol{\omega}} \quad (32)$$

---

### 5.5 仿真代码

**IMU仿真**

- 定义imu body坐标系的位置方程，椭圆，圆形等等。
- 定义imu body坐标系在惯性系下的欧拉角方程。
- 求导得到角速度、加速度。
- 设置噪声参数，利用imu的模型产生数据。

介绍下仿真代码：
> https://github.com/HeYijia/vio_data_simulation

---

### 5.6 习题

**基础作业，必做**

1. 设置IMU仿真代码中的不同的参数，生成Allen方差标定曲线。
   - Allan方差工具：
     - https://github.com/gaowenliang/imu_utils
     - https://github.com/rpng/kalibr_allan

2. 将IMU仿真代码中的欧拉积分替换成中值积分。

**提升作业，选做**

阅读从已有轨迹生成imu数据的论文，撰写总结推导：
- 2013年BMVC, Steven Lovegrove, **Spline Fusion: A continuous-time representation for visual-inertial fusion with application to rolling shutter cameras**.
