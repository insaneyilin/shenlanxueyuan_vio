# 第5讲 后端优化实践：逐行手写求解器

## 目录

1. **非线性最小二乘求解**
   - Solver流程回顾
   - Solver代码讲解

2. **滑动窗口算法**
   - 滑动窗口算法回顾
   - VINS-Mono中的滑动窗口算法

3. **作业**

---

## 1. 非线性最小二乘求解

### 1.1 Solver流程回顾

#### 非线性最小二乘问题求解：Solver

**高斯牛顿求解流程**

有如下最小二乘系统，对应的图模型如图所示：

$$
\xi^* = \arg\min_{\xi} \frac{1}{2} \sum_{i=1}^{n} \|r_i\|^2_{\Sigma_i} \tag{1}
$$

对应的高斯牛顿求解 Normal Equation：

$$
\underbrace{J^\top \Sigma^{-1} J}_{H \text{ or } \Lambda} \delta\xi = \underbrace{-J^\top \Sigma^{-1} r}_{b} \tag{2}
$$

即：

$$
\sum_{i=1}^{n} J_i^\top \Sigma_i^{-1} J_i \, \delta\xi = -\sum_{i=1}^{n} J_i^\top \Sigma_i^{-1} r_i \tag{3}
$$

---

#### SLAM问题中高斯牛顿方程的求解

**利用舒尔补加速SLAM问题的求解**

直接求解 $\Delta x = -H^{-1}b$，计算量大。解决办法：**舒尔补**，利用SLAM问题的稀疏性求解。

比如，某单目BA问题，其信息矩阵如图所示，可以将其分为：

$$
\begin{bmatrix} H_{pp} & H_{pl} \\ H_{lp} & H_{ll} \end{bmatrix} \begin{bmatrix} \Delta x_p^* \\ \Delta x_l^* \end{bmatrix} = \begin{bmatrix} -b_p \\ -b_l \end{bmatrix} \tag{4}
$$

可以利用舒尔补操作，使上式中信息矩阵变成下三角，从而得到：

$$
\left(H_{pp} - H_{pl} H_{ll}^{-1} H_{pl}^\top\right) \Delta x_p^* = -b_p + H_{pl} H_{ll}^{-1} b_l \tag{5}
$$

求得 $\Delta x_p^*$ 后，再计算 $\Delta x_l^*$：

$$
H_{ll} \Delta x_l^* = -b_l - H_{pl}^\top \Delta x_p^* \tag{6}
$$

---

#### Solver全流程回顾

```
误差函数 → 雅可比 → Schur补 → 线性求解器
                    ↓
              CSparse / CHOLMOD / PCG
```

**推荐阅读：**
1. Giorgio Grisetti et al. "A tutorial on graph-based SLAM". In: *IEEE Intelligent Transportation Systems Magazine* 2.4 (2010), pp. 31–43.
2. Rainer Kümmerle et al. "g2o: A general framework for graph optimization". In: *2011 IEEE International Conference on Robotics and Automation*. IEEE, 2011, pp. 3607–3613.
3. Manolis IA Lourakis and Antonis A Argyros. "SBA: A software package for generic sparse bundle adjustment". In: *ACM Transactions on Mathematical Software (TOMS)* 36.1 (2009), p. 2.

---

#### Solver求解中的小疑问

**1. 上节课说到信息矩阵 $H$ 不满秩，那求解的时候如何操作呢？**

- **使用LM算法**：加阻尼因子使得系统满秩，可求解，但是求得的结果可能会往零空间变化。
- **添加先验约束**，增加系统的可观性。比如 g2o tutorial 中对第一个pose的信息矩阵加上单位阵 $H_{[11]} += I$。
- ORB-SLAM、SVO 等求单目BA问题时，fix一个相机pose和一个特征点，或者fix两个相机pose，也是为了限定优化值不乱飘。

**那代码如何实现 fix 呢？**
- 添加超强先验，使得对应的信息矩阵巨大（如 $10^{15}$），就能使得 $\Delta x = 0$；
- 设定对应雅可比矩阵为0，意味着残差等于0。求解方程为 $(0 + \lambda I)\Delta x = 0$，只能 $\Delta x = 0$。

---

### 1.2 Solver代码讲解

#### 单目Bundle Adjustment求解代码讲解

**核心问题：矩阵块的对应关系，如何拼接信息矩阵。**

**顶点 (Vertex)：**
- id、维度、矩阵中的index
- 变量加法

**边 (Edge)：**
- 残差计算
- 雅可比矩阵计算
- 保存对应的顶点

**求解器 (Solver)：**
- LM算法
- Make H, b
- 线性求解器：QR, SVD, PCG, ...

代码框架和 g2o 类似 。

> Giorgio Grisetti et al. "g2o: A general framework for (hyper) graph optimization". In: *Tech. Rep.* (2011).

---

## 2. 滑动窗口算法

### 2.1 滑动窗口算法回顾

#### 第四讲滑动窗口算法回顾

**Toy Example：**

1. 如右图所示，在 $t \in [0, k]$ 时刻，系统中状态量为 $\xi_i, i \in [1, 6]$。第 $k'$ 时刻，加入新的观测和状态量 $\xi_7$。
2. 在第 $k$ 时刻，最小二乘优化完以后，marg掉变量 $\xi_1$。被marg的状态量记为 $x_m$，剩余的变量 $\xi_i, i \in [2, 5]$ 记为 $x_r$。
3. marg发生以后，$x_m$ 所有的变量以及对应的测量将被丢弃。同时，这部分信息通过marg操作传递给了保留变量 $x_r$。marg变量的信息跟 $\xi_6$ 不相关。
4. 第 $k'$ 时刻，加入新的状态量 $\xi_7$（记作 $x_n$）以及对应的观测，开始新一轮最小二乘优化。

- 🔴 红色：被marg变量以及测量约束
- 🟢 绿色：跟marg变量有关的保留变量
- 🔵 蓝色：和marg变量无关联的变量

---

#### 滑动窗口算法关键步骤可视化

- **步骤1：构建先验**
- **步骤2：先验 + 新测量信息 → 新的信息矩阵**

> 和直接Bundle Adjustment相比，多了一个**先验矩阵的维护**。

---

#### 滑动窗口算法中关键问题

**如何更新先验残差？**

- **目的**：虽然先验信息矩阵固定不变，但随着迭代的推进，变量被不断优化，先验残差需要跟随变化。否则，求解系统可能崩溃。
- **方法**：先验残差的变化可以使用一阶泰勒近似。

$$
b_p' = b_p + \frac{\partial b_p}{\partial x_p} \delta x_p = b_p - J_p^\top \Sigma^{-1} \frac{\partial r}{\partial x} \delta x_p = b_p - \Lambda_p \delta x_p \tag{7}
$$

---

### 2.2 VINS-Mono中的滑动窗口算法

#### Two-Way Marginalization

- 当滑动窗口中**第二新的图像帧为关键帧**，则 **marg最老的帧**，以及上面的路标点。
- 当滑动窗口中**第二新的图像帧不是关键帧**，则**丢弃这一帧上的视觉测量信息**，IMU预积分传给下一帧。

> 引自：Tong Qin, Peiliang Li, and Shaojie Shen. "VINS-Mono: A robust and versatile monocular visual-inertial state estimator". In: *IEEE Transactions on Robotics* 34.4 (2018), pp. 1004–1020.

---

#### VINS-Mono中的滑动窗口算法

代码讲解时间

---

## 3. 作业

### 基础题

**1. 完成单目Bundle Adjustment求解器 `problem.cc` 中的部分代码**
- 完成 `Problem::MakeHessian()` 中信息矩阵 $H$ 的计算。
- 完成 `Problem::SolveLinearSystem()` 中SLAM问题的求解。

**2. 完成滑动窗口算法测试函数**
- 完成 `Problem::TestMarginalize()` 中的代码，并通过测试。

> **说明**：为了便于查找作业位置，代码中留有 `TODO:: home work` 字样。

### 提升题

**Paper Reading**，请总结论文：优化过程中处理 $H$ 自由度的不同操作方式。

总结内容包括：具体处理方式、实验效果、结论。

> Zichao Zhang, Guillermo Gallego, and Davide Scaramuzza. "On the comparison of gauge freedom handling in optimization-based visual-inertial state estimation". In: *IEEE Robotics and Automation Letters* 3.3 (2018), pp. 2710–2717.
