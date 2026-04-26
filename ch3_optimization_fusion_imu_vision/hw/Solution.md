# ch3 Homework Solution

## 1. LM 算法

### 1.1 `μ` 迭代过程

LM 的标准线性系统为：

$$
(J^\top J + \mu I)\Delta x = -J^\top f
$$

在本作业代码 `backend/problem.cc` 中，对应流程是：

1. 初始化  
   - `mu_0 = tau * max(diag(H))`，其中 `H = J^T J`，`tau = 1e-5`。
2. 试探一步  
   - 先给 Hessian 对角加上 `mu`，求解 `delta_x`，更新状态。
3. 用 $\rho$ 判断这一步是否“有效下降”  
   - 代码实现：
     $$
     \rho = \frac{\chi_{old} - \chi_{new}}{\Delta x^\top(\mu \Delta x + b) + 10^{-3}}
     $$
4. 更新 `mu`（Nielsen 策略）
   - 若 `rho > 0`：接受步长，减小 `mu`，并重置 `ni=2`
   - 若 `rho <= 0`：拒绝步长，回滚状态，增大 `mu <- mu * ni, ni <- 2*ni`

**直觉**：
- `mu` 大：更像梯度下降，保守小步。
- `mu` 小：更像 Gauss-Newton，收敛更快。

---

### 1.2 曲线拟合 `y = ax^2 + bx + c`

#### 代码完成情况

- 修改文件：`ch3_optimization_fusion_imu_vision/hw/codes/app/CurveFitting.cpp`
- 修改内容：
  - 残差模型从 `exp(ax^2+bx+c)` 改为 `ax^2+bx+c`
  - Jacobian 改为 `[x^2, x, 1]`
  - 真值设为 `a=10, b=20, c=10`
  - 导出每轮 `chi` 和 `lambda` 到 `lm_iter_history.csv`

#### 运行方式

```bash
cd ch3_optimization_fusion_imu_vision/hw/scripts
./run_hw3_lm.sh
```

#### 实际运行输出（本次）

```text
iter: 0 , chi= 61202.7 , Lambda= 0.001
iter: 1 , chi= 108.898 , Lambda= 0.000333333
iter: 2 , chi= 108.898 , Lambda= 0.000222222
-------After optimization, we got these parameters :
12.4615 17.8343 10.1936
-------ground truth:
10.0,  20.0,  10.0
```

#### 结果分析

- `chi` 在前两轮快速下降，说明 LM 在初期找到有效下降方向。
- `lambda` 从 `1e-3` 下降到 `2.22e-4`，说明迭代被判定为“有效步”，算法逐步向 GN 模式靠近。
- 参数估计接近真值，但仍有偏差（与噪声、样本数量、初值相关）。

#### 可视化结果

- 迭代历史：`ch3_optimization_fusion_imu_vision/hw/results/lm_iter_history.csv`
- 曲线图：`ch3_optimization_fusion_imu_vision/hw/figures/lm_lambda_chi_curve.svg`

---

### 1.3 阻尼因子更新策略调研（Cui 2017）

参考文献提出更“自适应”的阻尼更新思想，本质是让阻尼更新与问题局部曲率、误差变化更紧密耦合。

与经典 LM（Marquardt/Nielsen）的对比：

1. **经典 LM**
   - 主要依据实际下降与预测下降比值 $\rho$。
   - 优点：简单、稳定、工程上成熟（g2o/ceres 广泛使用）。
   - 缺点：在部分病态问题上，阻尼更新可能偏保守或震荡。

2. **Cui 等方法**
   - 强调阻尼更新与问题结构特性联动，提升特定逆问题中的收敛效率。
   - 优点：在某些问题上更快、更稳。
   - 风险：策略复杂度增加，跨任务泛化不一定优于 Nielsen。

**用于 VIO 的判断**：
- 课程/工程实践阶段，优先推荐经典 Nielsen 策略（可解释性强、实现简单、鲁棒）。
- Cui 类策略可作为“选做增强”：在明显收敛慢或震荡的数据集上对比实验。

---

## 2. 公式推导

### 2.1 `f_15` 推导（对应讲义公式(15)）

令：

$$
s_k = \|f_k(x)\|^2,\quad
\Delta s_k = \|f_k(x+\Delta x)\|^2 - \|f_k(x)\|^2
$$

一阶泰勒近似：

$$
f_k(x+\Delta x) \approx f_k(x) + J_k\Delta x
$$

代入得：

$$
\Delta s_k \approx \|f_k + J_k\Delta x\|^2 - \|f_k\|^2
$$
$$
= (f_k + J_k\Delta x)^\top(f_k + J_k\Delta x) - f_k^\top f_k
$$
$$
= 2f_k^\top J_k\Delta x + (\Delta x)^\top J_k^\top J_k \Delta x
$$

即为 `f_15` 推导结果。  
其中常数项（与 $\Delta x$ 无关的部分）在后续对 $\Delta x$ 求导时可忽略。

---

### 2.2 `g_12` 推导（对应讲义公式(12)的阻尼更新）

由 LM 质量因子：

$$
\rho = \frac{F(x)-F(x+\Delta x)}{L(0)-L(\Delta x)}
$$

可得更新准则：

- $\rho < 0.25$：说明模型预测过于乐观或当前步不够可靠，应增大阻尼  
  $$\mu \leftarrow 2\mu$$
- $\rho > 0.75$：说明局部二次模型较可信，可减小阻尼，加快收敛  
  $$\mu \leftarrow \mu/3$$

这就是 Marquardt 的分段阻尼规则（讲义公式(12)）。  
它的本质是：根据“预测-实际一致性”动态在 GN 与 GD 之间切换步长激进程度。

---

## 3. 证明式(9)

待证（讲义式(9)）：

$$
\Delta x_{lm} = -\sum_{j=1}^{n}\frac{v_j^\top F'^\top}{\lambda_j+\mu}v_j
$$

其中 $J^\top J = V\Lambda V^\top$，$\Lambda=\text{diag}(\lambda_1,\dots,\lambda_n)$，$V=[v_1,\dots,v_n]$ 为正交矩阵。

### 证明

LM 方程：

$$
(J^\top J + \mu I)\Delta x = -F'^\top
$$

代入特征分解：

$$
(V\Lambda V^\top + \mu I)\Delta x = -F'^\top
$$

因 $I = VV^\top$，得：

$$
V(\Lambda+\mu I)V^\top \Delta x = -F'^\top
$$

两侧左乘 $V^\top$：

$$
(\Lambda+\mu I)(V^\top\Delta x) = -V^\top F'^\top
$$

故：

$$
V^\top\Delta x = -(\Lambda+\mu I)^{-1}V^\top F'^\top
$$

再左乘 $V$：

$$
\Delta x = -V(\Lambda+\mu I)^{-1}V^\top F'^\top
$$

展开为按特征向量基的求和形式：

$$
\Delta x = -\sum_{j=1}^{n}\frac{v_j^\top F'^\top}{\lambda_j+\mu}v_j
$$

证毕。

### 易错点

1. 忽略了 $V$ 的正交性（$V^{-1}=V^\top$）。
2. 将标量系数与向量乘法顺序写乱（标量可左右交换，向量/矩阵不行）。
3. 漏掉分母中的 `+ μ`，导致退化成 GN 表达式。

---

## 附：本次作业新增/修改文件

- `ch3_optimization_fusion_imu_vision/hw/codes/app/CurveFitting.cpp`
- `ch3_optimization_fusion_imu_vision/hw/codes/backend/problem.h`
- `ch3_optimization_fusion_imu_vision/hw/codes/backend/problem.cc`
- `ch3_optimization_fusion_imu_vision/hw/codes/CMakeLists.txt`
- `ch3_optimization_fusion_imu_vision/hw/scripts/run_hw3_lm.sh`
- `ch3_optimization_fusion_imu_vision/hw/scripts/plot_lm_history_svg.py`
- `ch3_optimization_fusion_imu_vision/hw/results/curve_fitting_console.log`
- `ch3_optimization_fusion_imu_vision/hw/results/lm_iter_history.csv`
- `ch3_optimization_fusion_imu_vision/hw/figures/lm_lambda_chi_curve.svg`
