# 第3讲：基于优化的IMU与视觉信息融合

## 目录

1. 基于Bundle Adjustment的VIO融合
2. 最小二乘问题的求解
   - 基础：最速下降法，牛顿法
   - 进阶：高斯牛顿法，LM算法的具体实现
   - 终极：鲁棒核函数的实现
3. VIO残差函数的构建
   - 视觉重投影误差
   - 预积分模型由来及意义
   - 预积分量方差的计算
4. 残差Jacobian的推导
   - 视觉重投影残差的Jacobian
   - IMU预积分残差的Jacobian

---

## Section 1: 基于Bundle Adjustment的VIO融合

### 视觉SLAM里的Bundle Adjustment问题

**已知条件：**
- 状态量初始值：特征点的三维坐标，相机的位姿
- 系统测量值：特征点在不同图像上的图像坐标

**问题：** 如何估计状态量的最优值？

**解决方式：** 构建误差函数，利用最小二乘得到状态量的最优估计

**符号定义：**
$$\min_{q,p,f} \sum_{i=1}^{m} \sum_{j=1}^{n} \left\| \pi(q_{w}^{c_i}, p_{w}^{c_i}, f_j) - z_{c_i}^{f_j} \right\|_{\Sigma_{ij}}^2 \quad (1)$$

其中：
- $q$：旋转四元数
- $p$：平移向量  
- $f$：特征点3D坐标
- $c_i$：第$i$个相机系
- $\pi(\cdot)$：投影函数
- $z_{c_i}^{f_j}$：$c_i$对$f_j$的观测
- $\Sigma_{ij}$：协方差矩阵

**在g2o或ceres中采用如下的求解方式**，实现细节涉及图优化框架的构建。

### VIO信息融合问题

**核心问题：**
- 如何构建IMU误差 $r_{b_i b_{i+1}}$？
- 如何设定多个信息源的权重？
- 如何求解？

VIO将视觉重投影误差与IMU预积分约束联合优化，构建完整的Bundle Adjustment问题。

---

## Section 2: 最小二乘问题的求解

### 2.1 基础：最速下降法，牛顿法

#### 最小二乘基础概念

**定义：** 找到一个$n$维的变量 $x^* \in \mathbb{R}^n$，使得损失函数 $F(x)$ 取局部最小值：

$$F(x) = \frac{1}{2}\sum_{i=1}^{m}(f_i(x))^2$$

其中 $f_i$ 是残差函数（比如测量值和预测值之间的差），且有 $m \geq n$。局部最小值指对任意 $\|x - x^*\| < \delta$ 有 $F(x^*) \leq F(x)$。

**损失函数泰勒展开：**

假设损失函数 $F(x)$ 是可导并且平滑的，因此，二阶泰勒展开：

$$F(x+\Delta x) = F(x) + J\Delta x + \frac{1}{2}\Delta x^\top H \Delta x + O(\|\Delta x\|^3) \quad (2)$$

其中 $J$ 和 $H$ 分别为损失函数 $F$ 对变量 $x$ 的一阶导和二阶导矩阵（Hessian矩阵）。

#### 损失函数泰勒展开性质

忽略泰勒展开的高阶项，损失函数变成了二次函数，可以轻易得到如下性质：

- 如果在点 $x_s$ 处有导数为0，则称这个点为**稳定点**
- 在点 $x_s$ 处对应的Hessian为 $H$：
  - 如果是**正定矩阵**（特征值都大于0），则 $x_s$ 处 $F(x)$ 为**局部最小值**
  - 如果是**负定矩阵**（特征值都小于0），则 $x_s$ 处 $F(x)$ 为**局部最大值**
  - 如果是**不定矩阵**（特征值有正有负），则 $x_s$ 处为**鞍点**

**求解法：**
- **直接求解**：线性最小二乘
- **迭代下降法**：适用于线性和非线性最小二乘

#### 迭代下降法求解：下降法

**迭代法初衷：** 找一个下降方向使损失函数随 $x$ 的迭代逐渐减小，直到 $x$ 收敛到 $x^*$：
$$F(x_{k+1}) < F(x_k)$$

分两步：
1. 找下降方向单位向量 $d$
2. 确定下降步长 $\alpha$

假设 $\alpha$ 足够小，对损失函数 $F(x)$ 进行一阶泰勒展开：
$$F(x + \alpha d) \approx F(x) + \alpha J d$$

只需寻找下降方向，满足：
$$J d < 0$$

通过 **line search** 方法找到下降的步长：
$$\alpha^* = \arg\min_{\alpha > 0}\{F(x + \alpha d)\}$$

#### 最速下降法和牛顿法

**最速下降法**（适用于迭代的开始阶段）：

从下降方向的条件可知：$J d = \|J\| \cos\theta$，$\theta$ 表示下降方向和梯度方向的夹角。当 $\theta = \pi$ 时：
$$d = -\frac{J^\top}{\|J\|}$$

即**梯度的负方向为最速下降方向**。

**缺点**：最优值附近震荡，收敛慢。

**牛顿法**（适用于最优值附近）：

在局部最优点 $x^*$ 附近，如果 $x + \Delta x$ 是最优解，则损失函数对 $\Delta x$ 的导数等于0，对公式(2)取一阶导有：
$$\frac{\partial}{\partial \Delta x}\left(F(x) + J\Delta x + \frac{1}{2}\Delta x^\top H \Delta x\right) = J^\top + H\Delta x = 0 \quad (3)$$

得到：
$$\Delta x = -H^{-1}J^\top$$

**缺点**：二阶导矩阵（Hessian）计算复杂。

#### 阻尼法（Damped Method）

将损失函数的二阶泰勒展开记作：
$$F(x + \Delta x) \approx L(\Delta x) \equiv F(x) + J\Delta x + \frac{1}{2}\Delta x^\top H \Delta x$$

求以下函数的最小化：
$$\Delta x \equiv \arg\min_{\Delta x} \left\{L(\Delta x) + \frac{1}{2}\mu \Delta x^\top \Delta x\right\}$$

其中 $\mu \geq 0$ 为**阻尼因子**，$\frac{1}{2}\mu \Delta x^\top \Delta x = \frac{1}{2}\mu\|\Delta x\|^2$ 是惩罚项。

对新的损失函数求一阶导，并令其等于0：
$$L'(\Delta x) + \mu\Delta x = 0$$
$$\Rightarrow (H + \mu I)\Delta x = -J^\top \quad (4)$$

---

### 2.2 进阶：高斯牛顿法，LM算法的具体实现

#### 非线性最小二乘

**符号说明：**

为了公式约简，可将残差组合成向量的形式：
$$f(x) = \begin{bmatrix} f_1(x) \\ \vdots \\ f_m(x) \end{bmatrix} \quad (5)$$

则有：$f^\top(x)f(x) = \sum_{i=1}^{m}(f_i(x))^2$

同理，如果记 $J_i(x) = \frac{\partial f_i(x)}{\partial x}$，则有：
$$\frac{\partial f(x)}{\partial x} = J = \begin{bmatrix} J_1(x) \\ \vdots \\ J_m(x) \end{bmatrix} \quad (6)$$

**基础：**

残差函数 $f(x)$ 为非线性函数，对其一阶泰勒近似有：
$$f(x + \Delta x) \approx l(\Delta x) \equiv f(x) + J\Delta x$$

**请特别注意，这里的 $J$ 是残差函数 $f$ 的雅克比矩阵。**

代入损失函数：
$$F(x + \Delta x) \approx L(\Delta x) \equiv \frac{1}{2}l(\Delta x)^\top l(\Delta x)$$
$$= \frac{1}{2}f^\top f + \Delta x^\top J^\top f + \frac{1}{2}\Delta x^\top J^\top J \Delta x \quad (7)$$
$$= F(x) + \Delta x^\top J^\top f + \frac{1}{2}\Delta x^\top J^\top J \Delta x$$

这样损失函数就近似成了一个二次函数，并且如果雅克比是满秩的，则 $J^\top J$ 正定，损失函数有最小值。

另外，易得：$F'(x) = (J^\top f)^\top$，以及 $F''(x) \approx J^\top J$。

#### Gauss-Newton 和 LM

**Gauss-Newton Method：**

令公式(7)的一阶导等于0，得到：
$$J^\top J \Delta x_{gn} = -J^\top f \quad (8)$$

上式就是通常论文里看到的 $H\Delta x_{gn} = b$，称其为 **normal equation**。

**The Levenberg-Marquardt Method：**

Levenberg (1944) 和 Marquardt (1963) 先后对高斯牛顿法进行了改进，求解过程中引入了阻尼因子：
$$(J^\top J + \mu I)\Delta x_{lm} = -J^\top f \quad \text{with } \mu \geq 0$$

**疑问：LM中阻尼因子有什么作用，它怎么设定呢？**

#### 阻尼因子的作用

- $\mu > 0$ 保证 $J^\top J + \mu I$ 正定，迭代朝着下降方向进行
- $\mu$ 非常大，则 $\Delta x_{lm} = -\frac{1}{\mu}J^\top f = -\frac{1}{\mu}F'(x)^\top$，接近**最速下降法**
- $\mu$ 比较小，则 $\Delta x_{lm} \approx \Delta x_{gn}$，接近**高斯牛顿法**

#### 阻尼因子初始值的选取

阻尼因子 $\mu$ 大小是相对于 $J^\top J$ 的元素而言的。半正定的信息矩阵 $J^\top J$ 特征值 $\{\lambda_j\}$ 和对应的特征向量为 $\{v_j\}$。对 $J^\top J$ 做特征值分解后有：$J^\top J = V\Lambda V^\top$ 可得：
$$\Delta x_{lm} = -\sum_{j=1}^{n}\frac{v_j^\top F'^\top}{\lambda_j + \mu}v_j \quad (9)$$

所以，一个简单的 $\mu_0$ 初始值的策略就是：
$$\mu_0 = \tau \cdot \max\left\{(J^\top J)_{ii}\right\}$$

通常，按需设定 $\tau \sim [10^{-8}, 1]$。

#### 阻尼因子 $\mu$ 的更新策略

**定性分析**，直观感受阻尼因子的更新：

1. 如果 $\Delta x \rightarrow F(x) \uparrow$，则 $\mu \uparrow \rightarrow \Delta x \downarrow$，增大阻尼减小步长，拒绝本次迭代
2. 如果 $\Delta x \rightarrow F(x) \downarrow$，则 $\mu \downarrow \rightarrow \Delta x \uparrow$，减小阻尼增大步长，加快收敛，减少迭代次数

**定量分析**，阻尼因子更新策略通过比例因子来确定的：
$$\rho = \frac{F(x) - F(x + \Delta x_{lm})}{L(0) - L(\Delta x_{lm})} \quad (10)$$

其中：
$$L(0) - L(\Delta x_{lm}) = -\Delta x_{lm}^\top J^\top f - \frac{1}{2}\Delta x_{lm}^\top J^\top J \Delta x_{lm}$$
$$= -\Delta x_{lm}^\top \left(-\frac{1}{2}b + \frac{1}{2}(J^\top J + \mu I - \mu I)\Delta x_{lm}\right) \quad (11)$$
$$= \frac{1}{2}\Delta x_{lm}^\top (\mu\Delta x_{lm} + b)$$

#### Marquardt 策略

首先比例因子分母始终大于0，如果：
- $\rho < 0$，则 $F(x) \uparrow$，应该 $\mu \uparrow \rightarrow \Delta x \downarrow$，增大阻尼减小步长
- 如果 $\rho > 0$ 且比较大，减小 $\mu$，让LM接近Gauss-Newton使得系统更快收敛
- 反之，如果是比较小的正数，则增大阻尼 $\mu$，缩小迭代步长

1963年Marquardt提出了一个如下的阻尼策略：
$$\text{if } \rho < 0.25: \quad \mu := \mu * 2$$
$$\text{elseif } \rho > 0.75: \quad \mu := \mu / 3 \quad (12)$$

#### Nielsen 策略（被g2o, ceres采用）

$$\text{if } \rho > 0:$$
$$\quad \mu := \mu * \max\left\{\frac{1}{3}, 1 - (2\rho - 1)^3\right\}; \quad \nu := 2 \quad (13)$$
$$\text{else:}$$
$$\quad \mu := \mu * \nu; \quad \nu := 2 * \nu$$

---

### 2.3 终极：鲁棒核函数的实现

#### 引言

最小二乘中遇到outlier怎么处理？核函数如何在代码中实现？

有多种方法，这里主要介绍g2o和ceres中使用的 **Triggs Correction**。

**Triggs Correction：**

鲁棒核函数直接作用残差 $f_k(x)$ 上，最小二乘函数变成了如下形式：
$$\min_x \frac{1}{2}\sum_k \rho(\|f_k(x)\|^2)$$

将误差的平方项记作 $s_k = \|f_k(x)\|^2$，则鲁棒核误差函数进行二阶泰勒展开有：
$$\frac{1}{2}\rho(s) = \frac{1}{2}\left(\text{const} + \rho'\Delta s + \frac{1}{2}\rho''\Delta s^2\right) \quad (14)$$

上述函数中 $\Delta s_k$ 的计算稍微复杂一点：
$$\Delta s_k = \|f_k(x + \Delta x)\|^2 - \|f_k(x)\|^2$$
$$\approx \|f_k + J_k\Delta x\|^2 - \|f_k(x)\|^2 \quad (15)$$
$$= 2f_k^\top J_k\Delta x + (\Delta x)^\top J_k^\top J_k\Delta x$$

公式(15)代入公式(14)有：
$$\frac{1}{2}\rho(s) \approx \frac{1}{2}\left(\rho'[2f_k^\top J_k\Delta x + (\Delta x)^\top J_k^\top J_k\Delta x] + \frac{1}{2}\rho''[2f_k^\top J_k\Delta x + (\Delta x)^\top J_k^\top J_k\Delta x]^2 + \text{const}\right)$$
$$\approx \rho'f_k^\top J_k\Delta x + \frac{1}{2}\rho'(\Delta x)^\top J_k^\top J_k\Delta x + \rho''(\Delta x)^\top J_k^\top f_k f_k^\top J_k\Delta x + \text{const}$$
$$= \rho'f_k^\top J_k\Delta x + \frac{1}{2}(\Delta x)^\top J_k^\top (\rho'I + 2\rho''f_k f_k^\top)J_k\Delta x + \text{const} \quad (16)$$

对公式(16)求和后，对变量 $\Delta x$ 求导，令其等于0，得到：
$$\sum_k J_k^\top (\rho'I + 2\rho''f_k f_k^\top)J_k\Delta x = -\sum_k \rho'J_k^\top f_k$$
$$\sum_k J_k^\top W J_k\Delta x = -\sum_k \rho'J_k^\top f_k \quad (17)$$

#### Example: Cauchy Cost Function

柯西鲁棒核函数的定义为：
$$\rho(s) = c^2\log\left(1 + \frac{s}{c^2}\right)$$

其中 $c$ 为控制参数。对 $s$ 的一阶导和二阶导为：
$$\rho'(s) = \frac{1}{1 + \frac{s}{c^2}}, \quad \rho''(s) = -\frac{1}{c^2}(\rho'(s))^2$$

#### 核函数拓展

**核函数控制参数的设定**

95% efficiency rule (Huber, 1981)：it provides an asymptotic efficiency 95% that of linear regression for the normal distribution.

- 如果残差 $f_i$ 是正态分布，Huber $c = 1.345$，Cauchy $c = 2.3849$
- 如果残差非正态分布，需估计残差方差，然后对残差归一化

**median absolute residual 方法：**
$$\sigma = 1.482 \cdot \text{med}(|r_i - \text{med}(r)|)$$

#### g2o代码样例

（此处应有g2o中鲁棒核函数的实现代码示例）

#### 回顾最小二乘求解步骤

1. 找到一个合适的关于状态量 $x$ 的残差函数 $f_i(x)$，后续用 $r$, err等表示
2. 计算残差函数对状态量 $x$ 的雅克比 $J$
3. 选定cost function以及其参数
4. LM算法求解

---

## Section 3: VIO残差函数的构建

### 基于滑动窗口的VIO Bundle Adjustment

$$\min_X \rho\left(\|r_p - J_p X\|_{\Sigma_p}^2\right) + \sum_{i \in B}\rho\left(\|r_B(z_{b_i b_{i+1}}, X)\|_{\Sigma_{b_i b_{i+1}}}^2\right) + \sum_{(i,j) \in F}\rho\left(\|r_C(z_{c_i}^{f_j}, X)\|_{\Sigma_{c_i}^{f_j}}^2\right) \quad (18)$$

其中：
- 第一项：prior（先验约束）
- 第二项：IMU error（IMU预积分误差）
- 第三项：image error（视觉重投影误差）

### 系统需要优化的状态量

为了节约计算量采用滑动窗口形式的Bundle Adjustment，在 $i$ 时刻，滑动窗口内待优化的系统状态量定义如下：
$$X = [x_n, x_{n+1}, \ldots, x_{n+N}, \lambda_m, \lambda_{m+1}, \ldots, \lambda_{m+M}] \quad (19)$$

$$x_i = [p_{w}^{b_i}, q_{w}^{b_i}, v_{w}^{b_i}, b_{a_i}, b_{g_i}]^\top, \quad i \in [n, n+N]$$

其中：
- $x_i$ 包含 $i$ 时刻IMU机体的在惯性坐标系中的位置、速度、姿态，以及IMU机体坐标系中的加速度和角速度的偏置量估计
- $n, m$ 分别是机体状态量、路标在滑动窗口里的起始时刻
- $N$：滑动窗口中关键帧数量
- $M$：被滑动窗口内所有关键帧观测到的路标数量

---

### 3.1 视觉重投影误差

**定义：** 一个特征点在归一化相机坐标系下的估计值与观测值的差。
$$r_C = \begin{bmatrix} \frac{x}{z} - u \\ \frac{y}{z} - v \end{bmatrix} \quad (20)$$

其中，待估计的状态量为特征点的三维空间坐标 $(x, y, z)^\top$，观测值 $(u, v)^\top$ 为特征在相机归一化平面的坐标。

#### 逆深度参数化

特征点在归一化相机坐标系与在相机坐标系下的坐标关系为：
$$\begin{bmatrix} x \\ y \\ z \end{bmatrix} = \frac{1}{\lambda}\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} \quad (21)$$

其中 $\lambda = \frac{1}{z}$ 称为**逆深度**。

#### VIO中基于逆深度的重投影误差

特征点逆深度在第 $i$ 帧中初始化得到，在第 $j$ 帧又被观测到，预测其在第 $j$ 中的坐标为：
$$\begin{bmatrix} x_{c_j} \\ y_{c_j} \\ z_{c_j} \\ 1 \end{bmatrix} = T_{bc}^{-1}T_{wb_j}^{-1}T_{wb_i}T_{bc}\begin{bmatrix} \frac{1}{\lambda}u_{c_i} \\ \frac{1}{\lambda}v_{c_i} \\ 1 \end{bmatrix} \quad (22)$$

视觉重投影误差为：
$$r_C = \begin{bmatrix} \frac{x_{c_j}}{z_{c_j}} - u_{c_j} \\ \frac{y_{c_j}}{z_{c_j}} - v_{c_j} \end{bmatrix} \quad (23)$$

---

### 3.2 预积分模型由来及意义

#### IMU测量值积分

IMU的真实值为 $\omega, a$，测量值为 $\tilde{\omega}, \tilde{a}$，则有：
$$\tilde{\omega}^b = \omega^b + b_g + n_g \quad (24)$$
$$\tilde{a}^b = q_{bw}(a^w + g^w) + b_a + n_a \quad (25)$$

上标 $g$ 表示gyro，$a$ 表示acc，$w$ 表示在世界坐标系world，$b$ 表示imu机体坐标系body。

PVQ对时间的导数可写成：
$$\dot{p}_{w}^{b_t} = v_{t}^{w}, \quad \dot{v}_{t}^{w} = a_{t}^{w}, \quad \dot{q}_{w}^{b_t} = q_{w}^{b_t} \otimes \begin{bmatrix} 0 \\ \frac{1}{2}\omega^{b_t} \end{bmatrix} \quad (26)$$

#### 从第 $i$ 时刻的PVQ对IMU的测量值进行积分得到第 $j$ 时刻的PVQ：

$$p_{w}^{b_j} = p_{w}^{b_i} + v_{i}^{w}\Delta t + \iint_{t \in [i,j]}(q_{w}^{b_t}a^{b_t} - g_w)\delta t^2$$
$$v_{j}^{w} = v_{i}^{w} + \int_{t \in [i,j]}(q_{w}^{b_t}a^{b_t} - g_w)\delta t$$
$$q_{w}^{b_j} = q_{w}^{b_i} \otimes \int_{t \in [i,j]}\begin{bmatrix} 0 \\ \frac{1}{2}\omega^{b_t} \end{bmatrix}\delta t \quad (27)$$

**问题：** 每次 $q_{w}^{b_t}$ 优化更新后，都需要重新进行积分，运算量较大。

#### IMU预积分

一个很简单的公式转换，就可以将积分模型转为预积分模型：
$$q_{w}^{b_t} = q_{w}^{b_i} \otimes q_{b_i}^{b_t} \quad (28)$$

那么，PVQ积分公式中的积分项则变成相对于第 $i$ 时刻的姿态，而不是相对于世界坐标系的姿态：
$$p_{w}^{b_j} = p_{w}^{b_i} + v_{i}^{w}\Delta t - \frac{1}{2}g_w\Delta t^2 + q_{w}^{b_i}\int_{t \in [i,j]}(q_{b_i}^{b_t}a^{b_t})\delta t^2$$
$$v_{j}^{w} = v_{i}^{w} - g_w\Delta t + q_{w}^{b_i}\int_{t \in [i,j]}(q_{b_i}^{b_t}a^{b_t})\delta t$$
$$q_{w}^{b_j} = q_{w}^{b_i} \otimes \int_{t \in [i,j]}\begin{bmatrix} 0 \\ \frac{1}{2}\omega^{b_t} \end{bmatrix}\delta t \quad (29)$$

#### 预积分量

预积分量仅仅跟IMU测量值有关，它将一段时间内的IMU数据直接积分起来就得到了预积分量：
$$\alpha_{b_i}^{b_j} = \iint_{t \in [i,j]}(q_{b_i}^{b_t}a^{b_t})\delta t^2$$
$$\beta_{b_i}^{b_j} = \int_{t \in [i,j]}(q_{b_i}^{b_t}a^{b_t})\delta t$$
$$q_{b_i}^{b_j} = \int_{t \in [i,j]}q_{b_i}^{b_t} \otimes \begin{bmatrix} 0 \\ \frac{1}{2}\omega^{b_t} \end{bmatrix}\delta t \quad (30)$$

重新整理下PVQ的积分公式，有：
$$\begin{bmatrix} p_{w}^{b_j} \\ v_{j}^{w} \\ q_{w}^{b_j} \\ b_{a_j} \\ b_{g_j} \end{bmatrix} = \begin{bmatrix} p_{w}^{b_i} + v_{i}^{w}\Delta t - \frac{1}{2}g_w\Delta t^2 + q_{w}^{b_i}\alpha_{b_i}^{b_j} \\ v_{i}^{w} - g_w\Delta t + q_{w}^{b_i}\beta_{b_i}^{b_j} \\ q_{w}^{b_i} \otimes q_{b_i}^{b_j} \\ b_{a_i} \\ b_{g_i} \end{bmatrix} \quad (31)$$

#### IMU的预积分误差

**预积分误差**定义：一段时间内IMU构建的预积分量作为测量值，对两时刻之间的状态量进行约束。

$$r_B = \begin{bmatrix} r_p \\ r_q \\ r_v \\ r_{b_a} \\ r_{b_g} \end{bmatrix} = \begin{bmatrix} q_{b_i}^{w}(p_{w}^{b_j} - p_{w}^{b_i} - v_{i}^{w}\Delta t + \frac{1}{2}g_w\Delta t^2) - \alpha_{b_i}^{b_j} \\ 2\left[q_{b_i}^{b_j*} \otimes (q_{w}^{b_i*} \otimes q_{w}^{b_j})\right]_{xyz} \\ q_{b_i}^{w}(v_{j}^{w} - v_{i}^{w} + g_w\Delta t) - \beta_{b_i}^{b_j} \\ b_{a_j} - b_{a_i} \\ b_{g_j} - b_{g_i} \end{bmatrix}_{15 \times 1} \quad (32)$$

上面误差中位移、速度、偏置都是直接相减得到。第二项是关于四元数的旋转误差，其中 $[\cdot]_{xyz}$ 表示只取四元数的虚部 $(x, y, z)$ 组成的三维向量。

#### 预积分的离散形式

这里使用 **mid-point方法**，即两个相邻时刻 $k$ 到 $k+1$ 的位姿是用两个时刻的测量值 $a, \omega$ 的平均值来计算：
$$\omega = \frac{1}{2}((\omega^{b_k} - b_{g_k}) + (\omega^{b_{k+1}} - b_{g_k}))$$
$$q_{b_i}^{b_{k+1}} = q_{b_i}^{b_k} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\omega\delta t \end{bmatrix}$$
$$a = \frac{1}{2}(q_{b_i}^{b_k}(a^{b_k} - b_{a_k}) + q_{b_i}^{b_{k+1}}(a^{b_{k+1}} - b_{a_k}))$$
$$\alpha_{b_i}^{b_{k+1}} = \alpha_{b_i}^{b_k} + \beta_{b_i}^{b_k}\delta t + \frac{1}{2}a\delta t^2$$
$$\beta_{b_i}^{b_{k+1}} = \beta_{b_i}^{b_k} + a\delta t$$
$$b_{a_{k+1}} = b_{a_k} + n_{b_{a_k}}\delta t$$
$$b_{g_{k+1}} = b_{g_k} + n_{b_{g_k}}\delta t \quad (33)$$

---

### 3.3 预积分量方差的计算

#### 预积分量的方差

**疑问：** 一个IMU数据作为测量值的噪声方差我们能够标定。现在，一段时间内多个IMU数据积分形成的预积分量的方差呢？

**Covariance Propagation：**

已知一个变量 $y = Ax, x \sim \mathcal{N}(0, \Sigma_x)$，则有 $\Sigma_y = A\Sigma_x A^\top$：
$$\Sigma_y = E((Ax)(Ax)^\top) = E(Axx^\top A^\top) = A\Sigma_x A^\top$$

所以，要推导预积分量的协方差，我们需要知道IMU噪声和预积分量之间的线性递推关系。

#### 假设已知了相邻时刻误差的线性传递方程：

$$\eta_{i_k} = F_{k-1}\eta_{i_{k-1}} + G_{k-1}n_{k-1} \quad (34)$$

比如：状态量误差为 $\eta_{i_k} = [\delta\theta_{i_k}, \delta v_{i_k}, \delta p_{i_k}]$，测量噪声为 $n_k = [n_k^g, n_k^a]$。

误差的传递由两部分组成：当前时刻的误差传递给下一时刻，当前时刻测量噪声传递给下一时刻。

**一个有趣的例子：** 综艺节目中常有传递信息的节目，前一个人根据上一个人的信息 + 自己的理解（测量）传递给下一个人，导致这个信息越传越错。

协方差矩阵可以通过递推计算得到：
$$\Sigma_{i_k} = F_{k-1}\Sigma_{i_{k-1}}F_{k-1}^\top + G_{k-1}\Sigma_n G_{k-1}^\top \quad (35)$$

其中，$\Sigma_n$ 是测量噪声的协方差矩阵，方差从 $i$ 时刻开始进行递推，$\Sigma_{ii} = 0$。

#### 状态误差线性递推公式的推导

**简介：**

通常对于状态量之间的递推关系是非线性的方程如 $x_k = f(x_{k-1}, u_{k-1})$，其中状态量为 $x$，$u$ 为系统的输入量。

我们可以用两种方法来推导状态误差传递的线性递推关系：
- 一种是基于一阶泰勒展开的误差递推方程
- 一种是基于误差随时间变化的递推方程

#### 基于一阶泰勒展开的误差递推方程

令状态量为 $x = \hat{x} + \delta x$，其中真值为 $\hat{x}$，误差为 $\delta x$。另外，输入量 $u$ 的噪声为 $n$。

**基于泰勒展开的误差传递（应用于EKF的协方差预测）：**

非线性系统 $x_k = f(x_{k-1}, u_{k-1})$ 的状态误差的线性递推关系如下：
$$\delta x_k = F\delta x_{k-1} + Gn_{k-1} \quad (36)$$

其中，$F$ 是状态量 $x_k$ 对状态量 $x_{k-1}$ 的雅克比矩阵，$G$ 是状态量 $x_k$ 对输入量 $u_{k-1}$ 的雅克比矩阵。

**证明：** 对非线性状态方程进行一阶泰勒展开有：
$$x_k = f(x_{k-1}, u_{k-1})$$
$$\hat{x}_k + \delta x_k = f(\hat{x}_{k-1} + \delta x_{k-1}, \hat{u}_{k-1} + n_{k-1})$$
$$\hat{x}_k + \delta x_k = f(\hat{x}_{k-1}, \hat{u}_{k-1}) + F\delta x_{k-1} + Gn_{k-1} \quad (37)$$

#### 基于误差随时间变化的递推方程

如果我们能够推导状态误差随时间变化的导数关系，比如：
$$\dot{\delta x} = A\delta x + Bn \quad (38)$$

则误差状态的传递方程为：
$$\delta x_k = \delta x_{k-1} + \dot{\delta x}_{k-1}\Delta t$$
$$\rightarrow \delta x_k = (I + A\Delta t)\delta x_{k-1} + B\Delta t n_{k-1} \quad (39)$$

**两方法对比：**

这两种推导方式的可以看出有：
$$F = I + A\Delta t, \quad G = B\Delta t \quad (40)$$

#### 基于误差随时间变化的递推方程（续）

第一种方法不是很好么，为什么会想着去弄误差随时间的变化呢？

这是因为VIO系统中已经知道了状态的导数和状态之间的转移矩阵。如：我们已经知道速度和状态量之间的关系：
$$\dot{v} = R a^b + g \quad (41)$$

那我们就可以推导速度的误差和状态误差之间的关系，再每一项上都加上各自的误差就有：
$$\dot{v} + \delta\dot{v} = R(I + [\delta\theta]_\times)(a^b + \delta a^b) + g + \delta g$$
$$\delta\dot{v} = R\delta a^b + R[\delta\theta]_\times a^b + \delta g$$
$$\delta\dot{v} = R\delta a^b - R[a^b]_\times\delta\theta + \delta g \quad (42)$$

由此就能以此类推，轻易写出整个 $A$ 和 $B$ 其他方程了。

#### 预积分的误差递推公式推导

首先回顾预积分的误差递推公式，将测量噪声也考虑进模型：
$$\omega = \frac{1}{2}((\omega^{b_k} + n_k^g - b_{g_k}) + (\omega^{b_{k+1}} + n_{k+1}^g - b_{g_k}))$$
$$q_{b_i}^{b_{k+1}} = q_{b_i}^{b_k} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\omega\delta t \end{bmatrix}$$
$$a = \frac{1}{2}(q_{b_i}^{b_k}(a^{b_k} + n_k^a - b_{a_k}) + q_{b_i}^{b_{k+1}}(a^{b_{k+1}} + n_{k+1}^a - b_{a_k}))$$
$$\alpha_{b_i}^{b_{k+1}} = \alpha_{b_i}^{b_k} + \beta_{b_i}^{b_k}\delta t + \frac{1}{2}a\delta t^2$$
$$\beta_{b_i}^{b_{k+1}} = \beta_{b_i}^{b_k} + a\delta t$$
$$b_{a_{k+1}} = b_{a_k} + n_{b_{a_k}}\delta t$$
$$b_{g_{k+1}} = b_{g_k} + n_{b_{g_k}}\delta t$$

确定误差传递的状态量、噪声量，然后开始构建传递方程。

#### 预积分误差传递的形式

用前面一阶泰勒展开的推导方式，我们希望能推导出如下的形式：
$$\begin{bmatrix} \delta\alpha_{b_{k+1}b'_{k+1}} \\ \delta\theta_{b_{k+1}b'_{k+1}} \\ \delta\beta_{b_{k+1}b'_{k+1}} \\ \delta b_{a_{k+1}} \\ \delta b_{g_{k+1}} \end{bmatrix} = F\begin{bmatrix} \delta\alpha_{b_k b'_k} \\ \delta\theta_{b_k b'_k} \\ \delta\beta_{b_k b'_k} \\ \delta b_{a_k} \\ \delta b_{g_k} \end{bmatrix} + G\begin{bmatrix} n_k^a \\ n_k^g \\ n_{k+1}^a \\ n_{k+1}^g \\ n_{b_{a_k}} \\ n_{b_{g_k}} \end{bmatrix} \quad (43)$$

$F, G$ 为两个时刻间的协方差传递矩阵。

#### 雅克比矩阵 $F, G$ 的最终形式

这里直接给出 $F, G$ 的最终形式：

$$F = \begin{bmatrix} I & f_{12} & I\delta t & -\frac{1}{4}(q_{b_i}^{b_k} + q_{b_i}^{b_{k+1}})\delta t^2 & f_{15} \\ 0 & I - [\omega]_\times & 0 & 0 & -I\delta t \\ 0 & f_{32} & I & -\frac{1}{2}(q_{b_i}^{b_k} + q_{b_i}^{b_{k+1}})\delta t & f_{35} \\ 0 & 0 & 0 & I & 0 \\ 0 & 0 & 0 & 0 & I \end{bmatrix} \quad (44)$$

$$G = \begin{bmatrix} \frac{1}{4}q_{b_i}^{b_k}\delta t^2 & g_{12} & \frac{1}{4}q_{b_i}^{b_{k+1}}\delta t^2 & g_{14} & 0 & 0 \\ 0 & \frac{1}{2}I\delta t & 0 & \frac{1}{2}I\delta t & 0 & 0 \\ \frac{1}{2}q_{b_i}^{b_k}\delta t & g_{32} & \frac{1}{2}q_{b_i}^{b_{k+1}}\delta t & g_{34} & 0 & 0 \\ 0 & 0 & 0 & 0 & I\delta t & 0 \\ 0 & 0 & 0 & 0 & 0 & I\delta t \end{bmatrix} \quad (45)$$

#### 其中的系数为：

$$f_{12} = \frac{\partial\alpha_{b_i}^{b_{k+1}}}{\partial\delta\theta_{b_k b'_k}} = -\frac{1}{4}(R_{b_i}^{b_k}[a^{b_k} - b_a]_\times\delta t^2 + R_{b_i}^{b_{k+1}}[(a^{b_{k+1}} - b_a)]_\times(I - [\omega]_\times\delta t)\delta t^2)$$

$$f_{32} = \frac{\partial\beta_{b_i}^{b_{k+1}}}{\partial\delta\theta_{b_k b'_k}} = -\frac{1}{2}(R_{b_i}^{b_k}[a^{b_k} - b_a]_\times\delta t + R_{b_i}^{b_{k+1}}[(a^{b_{k+1}} - b_a)]_\times(I - [\omega]_\times\delta t)\delta t)$$

$$f_{15} = \frac{\partial\alpha_{b_i}^{b_{k+1}}}{\partial\delta b_{g_k}} = -\frac{1}{4}(R_{b_i}^{b_{k+1}}[(a^{b_{k+1}} - b_a)]_\times\delta t^2)(-\delta t)$$

$$f_{35} = \frac{\partial\beta_{b_i}^{b_{k+1}}}{\partial\delta b_{g_k}} = -\frac{1}{2}(R_{b_i}^{b_{k+1}}[(a^{b_{k+1}} - b_a)]_\times\delta t)(-\delta t)$$

$$g_{12} = \frac{\partial\alpha_{b_i}^{b_{k+1}}}{\partial n_k^g} = -\frac{1}{4}(R_{b_i}^{b_{k+1}}[(a^{b_{k+1}} - b_a)]_\times\delta t^2)(\frac{1}{2}\delta t)$$

$$g_{32} = \frac{\partial\beta_{b_i}^{b_{k+1}}}{\partial n_k^g} = -\frac{1}{2}(R_{b_i}^{b_{k+1}}[(a^{b_{k+1}} - b_a)]_\times\delta t)(\frac{1}{2}\delta t) \quad (46)$$

---

## Section 4: 残差Jacobian的推导

### 4.1 视觉重投影残差的Jacobian

视觉残差为：
$$r_C = \begin{bmatrix} \frac{x_{c_j}}{z_{c_j}} - u_{c_j} \\ \frac{y_{c_j}}{z_{c_j}} - v_{c_j} \end{bmatrix}$$

对于第 $i$ 帧中的特征点，它投影到第 $j$ 帧相机坐标系下的值为：
$$\begin{bmatrix} x_{c_j} \\ y_{c_j} \\ z_{c_j} \\ 1 \end{bmatrix} = T_{bc}^{-1}T_{wb_j}^{-1}T_{wb_i}T_{bc}\begin{bmatrix} \frac{1}{\lambda}u_{c_i} \\ \frac{1}{\lambda}v_{c_i} \\ 1 \end{bmatrix}$$

拆成三维坐标形式为：
$$f = \begin{bmatrix} x_{c_j} \\ y_{c_j} \\ z_{c_j} \end{bmatrix} = R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}\frac{1}{\lambda}\begin{bmatrix} u_{c_i} \\ v_{c_i} \\ 1 \end{bmatrix} + R_{bc}^\top(R_{wb_j}^\top((R_{wb_i}p_{bc} + p_{w}^{b_i}) - p_{w}^{b_j}) - p_{bc}) \quad (60)$$

#### 再推导各类Jacobian之前，为了简化公式，先定义如下变量：

$$f_{b_i} = R_{bc}f_{c_i} + p_{bc}$$
$$f_w = R_{wb_i}f_{b_i} + p_{w}^{b_i}$$
$$f_{b_j} = R_{wb_j}^\top(f_w - p_{w}^{b_j}) \quad (61)$$

Jacobian为视觉误差对两个时刻的状态量、外参、以及逆深度求导：
$$J = \begin{bmatrix} \frac{\partial r_C}{\partial\delta p_{b_i b'_i}} & \frac{\partial r_C}{\partial\delta\theta_{b_i b'_i}} & \frac{\partial r_C}{\partial\delta p_{b_j b'_j}} & \frac{\partial r_C}{\partial\delta\theta_{b_j b'_j}} & \frac{\partial r_C}{\partial\delta p_{cc'}} & \frac{\partial r_C}{\partial\delta\theta_{cc'}} & \frac{\partial r_C}{\partial\delta\lambda} \end{bmatrix} \quad (62)$$

#### 根据链式法则，Jacobian的计算可以分两步走

**第一步** 误差对 $f_{c_j}$ 求导：
$$\frac{\partial r_C}{\partial f_{c_j}} = \begin{bmatrix} \frac{1}{z_{c_j}} & 0 & -\frac{x_{c_j}}{z_{c_j}^2} \\ 0 & \frac{1}{z_{c_j}} & -\frac{y_{c_j}}{z_{c_j}^2} \end{bmatrix} \quad (63)$$

**第二步** $f_{c_j}$ 对各状态量求导：

**1. 对 $i$ 时刻的状态量求导**

a. 对 $i$ 时刻位移求导：
$$\frac{\partial f_{c_j}}{\partial\delta p_{b_i b'_i}} = R_{bc}^\top R_{wb_j}^\top \quad (64)$$

b. 对 $i$ 时刻角度增量求导：
$$f_{c_j} = R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}f_{c_i} + R_{bc}^\top(R_{wb_j}^\top((R_{wb_i}p_{bc} + p_{w}^{b_i}) - p_{w}^{b_j}) - p_{bc}) \quad (65)$$

上面公式和 $i$ 时刻角度相关的量并不多，下面为了简化，直接丢弃了不相关的部分：
$$f_{c_j} = R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}f_{c_i} + R_{bc}^\top R_{wb_j}^\top R_{wb_i}p_{bc} + (\ldots)$$
$$= R_{bc}^\top R_{wb_j}^\top R_{wb_i}(R_{bc}f_{c_i} + p_{bc}) + (\ldots)$$
$$= R_{bc}^\top R_{wb_j}^\top R_{wb_i}f_{b_i} + (\ldots)$$

Jacobian为：
$$\frac{\partial f_{c_j}}{\partial\delta\theta_{b_i b'_i}} = \frac{\partial R_{bc}^\top R_{wb_j}^\top R_{wb_i}(I + [\delta\theta_{b_i b'_i}]_\times)f_{b_i}}{\partial\delta\theta_{b_i b'_i}} = -R_{bc}^\top R_{wb_j}^\top R_{wb_i}[f_{b_i}]_\times \quad (67)$$

**2. 对 $j$ 时刻的状态量求导**

a. 对位移求导：
$$\frac{\partial f_{c_j}}{\partial\delta p_{b_j b'_j}} = -R_{bc}^\top R_{wb_j}^\top \quad (68)$$

b. 对角度增量求导：
$$f_{c_j} = R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}f_{c_i} + R_{bc}^\top(R_{wb_j}^\top((R_{wb_i}p_{bc} + p_{w}^{b_i}) - p_{w}^{b_j}) - p_{bc})$$
$$= R_{bc}^\top R_{wb_j}^\top(R_{wb_i}(R_{bc}f_{c_i} + p_{bc}) + p_{w}^{b_i} - p_{w}^{b_j}) + (\ldots)$$
$$= R_{bc}^\top R_{wb_j}^\top(f_w - p_{w}^{b_j}) + (\ldots)$$

Jacobian为：
$$\frac{\partial f_{c_j}}{\partial\delta\theta_{b_j b'_j}} = \frac{\partial R_{bc}^\top(I - [\delta\theta_{b_j b'_j}]_\times)R_{wb_j}^\top(f_w - p_{w}^{b_j})}{\partial\delta\theta_{b_j b'_j}} = R_{bc}^\top[f_{b_j}]_\times \quad (70)$$

**3. 对IMU和相机之间的外参求导**

a. 对位移求导：
$$\frac{\partial f_{c_j}}{\partial\delta p_{cc'}} = R_{bc}^\top(R_{wb_j}^\top R_{wb_i} - I_{3\times3}) \quad (71)$$

b. 对角度增量求导，由于 $f_{c_j}$ 都和 $R_{bc}$ 有关，并且比较复杂，所以这次分两部分求导：
$$f_{c_j} = R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}f_{c_i} + R_{bc}^\top(R_{wb_j}^\top((R_{wb_i}p_{bc} + p_{w}^{b_i}) - p_{w}^{b_j}) - p_{bc}) = f_{c_j}^1 + f_{c_j}^2$$

第一部分Jacobian为：
$$\frac{\partial f_{c_j}^1}{\partial\delta\theta_{cc'}} = \frac{\partial(I - [\delta\theta_{cc'}]_\times)R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}(I + [\delta\theta_{cc'}]_\times)f_{c_i}}{\partial\delta\theta_{cc'}}$$

分子可写成：
$$\frac{\partial R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}[\delta\theta_{cc'}]_\times f_{c_i} - [\delta\theta_{cc'}]_\times R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}f_{c_i} + o^2(\delta\theta_{cc'}) + (\ldots)}{\partial\delta\theta_{cc'}}$$

那么，第一部分的Jacobian为：
$$\frac{\partial f_{c_j}^1}{\partial\delta\theta_{cc'}} = -R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}[f_{c_i}]_\times + [R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}f_{c_i}]_\times \quad (74)$$

第二部分的Jacobian为：
$$\frac{\partial f_{c_j}^2}{\partial\delta\theta_{cc'}} = \frac{\partial(I - [\delta\theta_{cc'}]_\times)R_{bc}^\top(R_{wb_j}^\top((R_{wb_i}p_{bc} + p_{w}^{b_i}) - p_{w}^{b_j}) - p_{bc})}{\partial\delta\theta_{cc'}}$$
$$= [R_{bc}^\top(R_{wb_j}^\top((R_{wb_i}p_{bc} + p_{w}^{b_i}) - p_{w}^{b_j}) - p_{bc})]_\times \quad (75)$$

两个Jacobian相加就是视觉误差对外参中的角度增量的最终结果。

**4. 视觉误差对特征逆深度的求导**
$$\frac{\partial f_{c_j}}{\partial\delta\lambda} = \frac{\partial f_{c_j}}{\partial f_{c_i}}\frac{\partial f_{c_i}}{\partial\delta\lambda} = R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}(-\frac{1}{\lambda^2}\begin{bmatrix} u_{c_i} \\ v_{c_i} \\ 1 \end{bmatrix}) = -\frac{1}{\lambda}R_{bc}^\top R_{wb_j}^\top R_{wb_i}R_{bc}f_{c_i} \quad (76)$$

---

### 4.2 IMU预积分残差的雅克比

#### IMU误差相对于优化变量的Jacobian

在求解非线性方程时，需要知道误差 $e_B$ 对两个关键帧 $i, j$ 的状态量 $p, q, v, b_a, b_g$ 的Jacobian。

$$e_B(x_i, x_j) = \begin{bmatrix} r_p \\ r_q \\ r_v \\ r_{b_a} \\ r_{b_g} \end{bmatrix} = \begin{bmatrix} q_{b_i}^{w}(p_{w}^{b_j} - p_{w}^{b_i} - v_{i}^{w}\Delta t + \frac{1}{2}g_w\Delta t^2) - \alpha_{b_i}^{b_j} \\ 2[q_{b_i}^{b_j*} \otimes (q_{w}^{b_i*} \otimes q_{w}^{b_j})]_{xyz} \\ q_{b_i}^{w}(v_{j}^{w} - v_{i}^{w} + g_w\Delta t) - \beta_{b_i}^{b_j} \\ b_{a_j} - b_{a_i} \\ b_{g_j} - b_{g_i} \end{bmatrix}_{15 \times 1}$$

对 $i, j$ 时刻的状态量 $p, q, v$ 求导还是比较直观的，直接对误差公式进行计算就行。但是对 $i$ 时刻的 $b_{a_i}, b_{g_i}$ 求导就显得十分复杂，下面我们详细讨论。

#### IMU预积分残差的雅克比（续）

因为 $i$ 时刻的bias相关的预积分计算是通过迭代一步一步累计递推的，可以算但是太复杂。所以对于预积分量直接在 $i$ 时刻的bias附近用一阶泰勒展开来近似，而不用真的去迭代计算。

$$\alpha_{b_i}^{b_j} \approx \bar{\alpha}_{b_i}^{b_j} + J_{b_a}^\alpha\delta b_{a_i} + J_{b_g}^\alpha\delta b_{g_i}$$
$$\beta_{b_i}^{b_j} \approx \bar{\beta}_{b_i}^{b_j} + J_{b_a}^\beta\delta b_{a_i} + J_{b_g}^\beta\delta b_{g_i}$$
$$q_{b_i}^{b_j} \approx \bar{q}_{b_i}^{b_j} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}J_{b_g}^q\delta b_{g_i} \end{bmatrix} \quad (77)$$

其中 $J_{b_a}^\alpha = \frac{\partial\alpha_{b_i}^{b_j}}{\partial\delta b_{a_i}}, J_{b_g}^\alpha = \frac{\partial\alpha_{b_i}^{b_j}}{\partial\delta b_{g_i}}, J_{b_a}^\beta = \frac{\partial\beta_{b_i}^{b_j}}{\partial\delta b_{a_i}}, J_{b_g}^\beta = \frac{\partial\beta_{b_i}^{b_j}}{\partial\delta b_{g_i}}, J_{b_g}^q = \frac{\partial q_{b_i}^{b_j}}{\partial\delta b_{g_i}}$ 表示预积分量对 $i$ 时刻的bias求导。

这些雅克比根据前面讨论的协方差传递公式，能一步步递推得到：
$$J_{k+1} = FJ_k \quad (78)$$

#### 下面我们来讨论IMU误差相对于两帧的PVQ的Jacobian：

由于 $r_p$ 和 $r_v$ 的误差形式很相近，对各状态量求导的Jacobian形式也很相似，所以这里只对 $r_v$ 的推导进行详细介绍。

**(1) 对 $i$ 时刻位移Jacobian**
$$\frac{\partial r_v}{\partial\delta p_{b_i b'_i}} = 0 \quad (79)$$

**(2) 对 $i$ 时刻旋转Jacobian**
$$\frac{\partial r_v}{\partial\delta\theta_{b_i b'_i}} = \frac{\partial(q_{w}^{b_i} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\delta\theta_{b_i b'_i} \end{bmatrix})^{-1}(v_{j}^{w} - v_{i}^{w} + g_w\Delta t)}{\partial\delta\theta_{b_i b'_i}}$$
$$= \frac{\partial(R_{w}^{b_i}\exp([\delta\theta_{b_i b'_i}]_\times))^{-1}(v_{j}^{w} - v_{i}^{w} + g_w\Delta t)}{\partial\delta\theta_{b_i b'_i}}$$
$$= \frac{\partial\exp([-\delta\theta_{b_i b'_i}]_\times)R_{b_i}^{w}(v_{j}^{w} - v_{i}^{w} + g_w\Delta t)}{\partial\delta\theta_{b_i b'_i}} \quad (80)$$

上式可写为：
$$\frac{\partial r_v}{\partial\delta\theta_{b_i b'_i}} = \frac{\partial(I - [\delta\theta_{b_i b'_i}]_\times)R_{b_i}^{w}(v_{j}^{w} - v_{i}^{w} + g_w\Delta t)}{\partial\delta\theta_{b_i b'_i}}$$
$$= \frac{\partial-[\delta\theta_{b_i b'_i}]_\times R_{b_i}^{w}(v_{j}^{w} - v_{i}^{w} + g_w\Delta t)}{\partial\delta\theta_{b_i b'_i}}$$
$$= \frac{\partial[R_{b_i}^{w}(v_{j}^{w} - v_{i}^{w} + g_w\Delta t)]_\times\delta\theta_{b_i b'_i}}{\partial\delta\theta_{b_i b'_i}}$$
$$= [R_{b_i}^{w}(v_{j}^{w} - v_{i}^{w} + g_w\Delta t)]_\times \quad (81)$$

**(3) 对 $i$ 时刻速度Jacobian：**
$$\frac{\partial r_v}{\partial\delta v_{i}^{w}} = -R_{b_i}^{w} \quad (82)$$

**(4) 对 $i$ 时刻的加速度bias的Jacobian**，注意bias量只和预积分 $\beta$ 有关：
$$\frac{\partial r_v}{\partial\delta b_{a_i}} = -\frac{\partial\beta_{b_i}^{b_j}}{\partial\delta b_{a_i}} = -J_{b_a}^\beta \quad (83)$$

#### IMU角度误差相对优化变量的Jacobian

**(1) 对 $i$ 时刻姿态求导**
$$\frac{\partial r_q}{\partial\delta\theta_{b_i b'_i}} = \frac{\partial 2[q_{b_i}^{b_j*} \otimes (q_{w}^{b_i*} \otimes q_{w}^{b_j})]_{xyz}}{\partial\delta\theta_{b_i b'_i}}$$
$$= \frac{\partial 2[q_{b_i}^{b_j*} \otimes (q_{w}^{b_i} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\delta\theta_{b_i b'_i} \end{bmatrix})^* \otimes q_{w}^{b_j}]_{xyz}}{\partial\delta\theta_{b_i b'_i}}$$
$$= \frac{\partial -2[(q_{b_i}^{b_j*} \otimes (q_{w}^{b_i} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\delta\theta_{b_i b'_i} \end{bmatrix})^* \otimes q_{w}^{b_j})^*]_{xyz}}{\partial\delta\theta_{b_i b'_i}}$$
$$= \frac{\partial -2[q_{w}^{b_j*} \otimes (q_{w}^{b_i} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\delta\theta_{b_i b'_i} \end{bmatrix}) \otimes q_{b_i}^{b_j}]_{xyz}}{\partial\delta\theta_{b_i b'_i}} \quad (84)$$

上式可化简为：
$$\frac{\partial r_q}{\partial\delta\theta_{b_i b'_i}} = -2\begin{bmatrix} 0 & I \end{bmatrix}\frac{\partial[q_{w}^{b_j*} \otimes (q_{w}^{b_i} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\delta\theta_{b_i b'_i} \end{bmatrix}) \otimes q_{b_i}^{b_j}]}{\partial\delta\theta_{b_i b'_i}}$$
$$= -2\begin{bmatrix} 0 & I \end{bmatrix}[q_{w}^{b_j*} \otimes q_{w}^{b_i}]_L[q_{b_i}^{b_j}]_R\begin{bmatrix} 0 \\ \frac{1}{2}I \end{bmatrix} \quad (85)$$

其中 $[\cdot]_L$ 和 $[\cdot]_R$ 为四元数转为左/右旋转矩阵的算子。

**(2) 角度误差对 $j$ 时刻姿态求导**
$$\frac{\partial r_q}{\partial\delta\theta_{b_j b'_j}} = \frac{\partial 2[q_{b_i}^{b_j*} \otimes q_{w}^{b_i*} \otimes q_{w}^{b_j} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\delta\theta_{b_j b'_j} \end{bmatrix}]_{xyz}}{\partial\delta\theta_{b_j b'_j}}$$
$$= \frac{\partial 2[[q_{b_i}^{b_j*} \otimes q_{w}^{b_i*} \otimes q_{w}^{b_j}]_L\begin{bmatrix} 1 \\ \frac{1}{2}\delta\theta_{b_j b'_j} \end{bmatrix}]_{xyz}}{\partial\delta\theta_{b_j b'_j}}$$
$$= 2\begin{bmatrix} 0 & I \end{bmatrix}[q_{b_i}^{b_j*} \otimes q_{w}^{b_i*} \otimes q_{w}^{b_j}]_L\begin{bmatrix} 0 \\ \frac{1}{2}I \end{bmatrix} \quad (86)$$

**(3) 角度误差对 $i$ 时刻陀螺仪偏置 $b_{g_i}$**
$$\frac{\partial r_q}{\partial\delta b_{g_i}} = \frac{\partial 2[(q_{b_i}^{b_j} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}J_{b_g}^q\delta b_{g_i} \end{bmatrix})^* \otimes q_{w}^{b_i*} \otimes q_{w}^{b_j}]_{xyz}}{\partial\delta b_{g_i}}$$
$$= \frac{\partial -2[((q_{b_i}^{b_j} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}J_{b_g}^q\delta b_{g_i} \end{bmatrix})^* \otimes q_{w}^{b_i*} \otimes q_{w}^{b_j})^*]_{xyz}}{\partial\delta b_{g_i}}$$
$$= \frac{\partial -2[q_{w}^{b_j*} \otimes q_{w}^{b_i} \otimes (q_{b_i}^{b_j} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}J_{b_g}^q\delta b_{g_i} \end{bmatrix})]_{xyz}}{\partial\delta b_{g_i}}$$
$$= -2\begin{bmatrix} 0 & I \end{bmatrix}[q_{w}^{b_j*} \otimes q_{w}^{b_i} \otimes q_{b_i}^{b_j}]_L\begin{bmatrix} 0 \\ \frac{1}{2}J_{b_g}^q \end{bmatrix} \quad (87)$$

---

## 作业

1. **样例代码给出了使用LM算法来估计曲线 $y = \exp(ax^2 + bx + c)$ 参数 $a, b, c$ 的完整过程。**
   - 请绘制样例代码中LM阻尼因子 $\mu$ 随着迭代变化的曲线图
   - 将曲线函数改成 $y = ax^2 + bx + c$，请修改样例代码中残差计算、雅克比计算等函数，完成曲线参数估计
   - 如果有实现其他阻尼因子更新策略可加分（选做）

2. **公式推导**，根据课程知识，完成 $F, G$ 中如下两项的推导过程：
   - $f_{15} = \frac{\partial\alpha_{b_i}^{b_{k+1}}}{\partial\delta b_{g_k}} = -\frac{1}{4}(R_{b_i}^{b_{k+1}}[(a^{b_{k+1}} - b_a)]_\times\delta t^2)(-\delta t)$
   - $g_{12} = \frac{\partial\alpha_{b_i}^{b_{k+1}}}{\partial n_k^g} = -\frac{1}{4}(R_{b_i}^{b_{k+1}}[(a^{b_{k+1}} - b_a)]_\times\delta t^2)(\frac{1}{2}\delta t)$

3. **证明式(9)**：
   $$\Delta x_{lm} = -\sum_{j=1}^{n}\frac{v_j^\top F'^\top}{\lambda_j + \mu}v_j$$
