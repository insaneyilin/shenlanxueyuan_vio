# 第4讲 基于滑动窗口算法的VIO系统：可观性和一致性

## 目录

1. 从高斯分布到信息矩阵
   - SLAM和高斯分布
   - 从两个简单例子窥探协方差和信息矩阵

2. 舒尔补应用：边际概率，条件概率
   - 舒尔补
   - 舒尔补与条件概率和边际概率
   - 总结

3. 滑动窗口算法
   - 图优化基础
   - 基于边际概率的滑动窗口算法

4. 滑动窗口中的FEJ算法
   - 滑动窗口算法的系统回顾及深入剖析
   - 系统可观性
   - 滑动窗口算法中存在的问题以及FEJ算法

5. 作业


## Section 1：从高斯分布到信息矩阵

### SLAM和高斯分布

**SLAM问题概率建模**

考虑某个状态ξ，以及一次与该变量相关的观测r_i。由于噪声的存在，观测服从概率分布p(r_i|ξ)。

多次观测时，各个测量值相互独立，则多个测量r = (r_1, ..., r_n)^⊤构建的似然概率为：
$$p(\mathbf{r}|\boldsymbol{\xi}) = \prod_i p(\mathbf{r}_i|\boldsymbol{\xi}) \qquad (1)$$

如果知道机器人状态的先验信息p(ξ)，如GPS、车轮码盘信息等，则根据Bayes法则，有后验概率：
$$p(\boldsymbol{\xi}|\mathbf{r}) = \frac{p(\mathbf{r}|\boldsymbol{\xi})p(\boldsymbol{\xi})}{p(\mathbf{r})} \qquad (2)$$

通过最大后验估计，获得系统状态的最优估计：
$$\boldsymbol{\xi}_{\text{MAP}} = \arg\max_{\boldsymbol{\xi}} p(\boldsymbol{\xi}|\mathbf{r}) \qquad (3)$$

**SLAM问题求解**

后验公式(2)中分母跟状态量无关，舍弃。最大后验变成了：
$$\boldsymbol{\xi}_{\text{MAP}} = \arg\max_{\boldsymbol{\xi}} \prod_i p(\mathbf{r}_i|\boldsymbol{\xi})p(\boldsymbol{\xi}) \qquad (4)$$

即
$$\boldsymbol{\xi}_{\text{MAP}} = \arg\min_{\boldsymbol{\xi}} \left[-\sum_i \log p(\mathbf{r}_i|\boldsymbol{\xi}) - \log p(\boldsymbol{\xi})\right] \qquad (5)$$

如果假设观测值服从多元高斯分布：
$$p(\mathbf{r}_i|\boldsymbol{\xi}) = \mathcal{N}(\boldsymbol{\mu}_i, \boldsymbol{\Sigma}_i), \quad p(\boldsymbol{\xi}) = \mathcal{N}(\boldsymbol{\mu}_\xi, \boldsymbol{\Sigma}_\xi) \qquad (6)$$

则有：
$$\boldsymbol{\xi}_{\text{MAP}} = \arg\min_{\boldsymbol{\xi}} \sum_i \|\mathbf{r}_i - \boldsymbol{\mu}_i\|_{\boldsymbol{\Sigma}_i}^2 + \|\boldsymbol{\xi} - \boldsymbol{\mu}_\xi\|_{\boldsymbol{\Sigma}_\xi}^2 \qquad (7)$$

这个最小二乘的求解可以使用上节课的解法：
$$\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J}\delta\boldsymbol{\xi} = -\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{r} \qquad (8)$$

**高斯分布和协方差矩阵**

多元高斯分布：零均值的多元高斯分布有如下概率形式：
$$p(\mathbf{x}) = \frac{1}{Z}\exp\left(-\frac{1}{2}\mathbf{x}^\top\boldsymbol{\Sigma}^{-1}\mathbf{x}\right)$$

其中Σ是协方差矩阵，协方差矩阵的逆记作Λ = Σ^(-1)。

比如变量X为三维的变量时，协方差矩阵为：
$$\boldsymbol{\Sigma} = \begin{bmatrix} \Sigma_{11} & \Sigma_{12} & \Sigma_{13} \\ \Sigma_{21} & \Sigma_{22} & \Sigma_{23} \\ \Sigma_{31} & \Sigma_{32} & \Sigma_{33} \end{bmatrix} \qquad (9)$$

其中Σ_ij = E(x_i x_j)为对应元素求期望。

本节课的主题：当维数变大时，求解计算量巨大。如何优雅的从多元高斯分布中丢弃变量？
$$p(x, y) \rightarrow p(x) \text{ or } p(y)$$


### 从两个简单例子窥探协方差和信息矩阵

**Toy Example 1**

样例：设x_2为室外的温度，x_1, x_3分别为房间1和房间3的室内温度：
$$\begin{aligned} x_2 &= v_2 \\ x_1 &= w_1 x_2 + v_1 \\ x_3 &= w_3 x_2 + v_3 \end{aligned} \qquad (10)$$

其中，v_i相互独立，且各自服从协方差为σ_i^2的高斯分布。

这两个例子来源于David Mackay. "The humble Gaussian distribution" (2006)。

**样例对应的状态量协方差矩阵**

从上述关系，根据协方差公式的计算方式，我们可以写出x的协方差矩阵，先从对角元素开始计算：
$$\begin{aligned} \Sigma_{11} &= E(x_1 x_1) = E((w_1 v_2 + v_1)(w_1 v_2 + v_1)) \\ &= w_1^2 E(v_2^2) + 2w_1 E(v_1 v_2) + E(v_1^2) \\ &= w_1^2\sigma_2^2 + \sigma_1^2 \end{aligned} \qquad (11)$$

同理有Σ_22 = σ_2^2, Σ_33 = w_3^2 σ_2^2 + σ_3^2.

对于协方差矩阵的非对角元素：
$$\begin{aligned} \Sigma_{12} &= E(x_1 x_2) = E((w_1 v_2 + v_1)v_2) = w_1\sigma_2^2 \\ \Sigma_{13} &= E((w_1 v_2 + v_1)(w_3 v_2 + v_3)) = w_1 w_3 \sigma_2^2 \end{aligned} \qquad (12)$$

以此类推，可以得到整个协方差矩阵：
$$\boldsymbol{\Sigma} = \begin{bmatrix} w_1^2\sigma_2^2 + \sigma_1^2 & w_1\sigma_2^2 & w_1 w_3\sigma_2^2 \\ w_1\sigma_2^2 & \sigma_2^2 & w_3\sigma_2^2 \\ w_1 w_3\sigma_2^2 & w_3\sigma_2^2 & w_3^2\sigma_2^2 + \sigma_3^2 \end{bmatrix} \qquad (13)$$

**对应的协方差矩阵的逆呢？**

通过计算联合高斯分布从而得到协方差矩阵的逆：

$$p(x_1, x_2, x_3) = p(x_2)p(x_1|x_2)p(x_3|x_2)$$
$$= \frac{1}{Z_2}\exp\left(-\frac{x_2^2}{2\sigma_2^2}\right) \cdot \frac{1}{Z_1}\exp\left(-\frac{(x_1 - w_1 x_2)^2}{2\sigma_1^2}\right) \cdot \frac{1}{Z_3}\exp\left(-\frac{(x_3 - w_3 x_2)^2}{2\sigma_3^2}\right) \qquad (14)$$

利用指数性质求出联合概率分布：
$$= \frac{1}{Z}\exp\left(-\frac{1}{2}\begin{bmatrix} x_1 & x_2 & x_3 \end{bmatrix} \begin{bmatrix} \frac{1}{\sigma_1^2} & -\frac{w_1}{\sigma_1^2} & 0 \\ -\frac{w_1}{\sigma_1^2} & \frac{w_1^2}{\sigma_1^2} + \frac{1}{\sigma_2^2} + \frac{w_3^2}{\sigma_3^2} & -\frac{w_3}{\sigma_3^2} \\ 0 & -\frac{w_3}{\sigma_3^2} & \frac{1}{\sigma_3^2} \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \\ x_3 \end{bmatrix}\right) \qquad (15)$$

**样例1对应的信息矩阵**

由此得到协方差矩阵的逆，即信息矩阵：
$$\boldsymbol{\Lambda} = \boldsymbol{\Sigma}^{-1} = \begin{bmatrix} \frac{1}{\sigma_1^2} & -\frac{w_1}{\sigma_1^2} & 0 \\ -\frac{w_1}{\sigma_1^2} & \frac{w_1^2}{\sigma_1^2} + \frac{1}{\sigma_2^2} + \frac{w_3^2}{\sigma_3^2} & -\frac{w_3}{\sigma_3^2} \\ 0 & -\frac{w_3}{\sigma_3^2} & \frac{1}{\sigma_3^2} \end{bmatrix} \qquad (16)$$

注意：信息矩阵中有两个元素为0，它有什么具体含义呢？协方差逆矩阵中如果坐标为(i, j)的元素为0，表示元素i和j关于其他变量条件独立，上面的例子中意味着变量x_1和x_3关于x_2条件独立。

协方差元素 vs 信息矩阵元素：假设室内温度和室外温度正相关（w_i > 0），

- 协方差中非对角元素Σ_ij > 0表示两变量是正相关。
- 信息矩阵中非对角元素为负数，甚至为0。Λ_12 < 0表示在变量x_3发生的条件下，元素x_1和x_2正相关。

**Toy Example 2**

样例：比如特征三角化，两个相机pose得到特征三维坐标：
$$x_2 = w_1 x_1 + w_3 x_3 + v_2 \qquad (17)$$

同理，根据协方差矩阵的定义，可以得到协方差矩阵：
$$\boldsymbol{\Sigma} = \begin{bmatrix} \sigma_1^2 & w_1\sigma_1^2 & 0 \\ w_1\sigma_1^2 & \sigma_2^2 + w_1^2\sigma_1^2 + w_3^2\sigma_3^2 & w_3\sigma_3^2 \\ 0 & w_3\sigma_3^2 & \sigma_3^2 \end{bmatrix}$$

协方差矩阵中非对角元素为0表示变量之间没有相关性。这是否意味着信息矩阵中也会为0呢？

**样例2协方差矩阵的逆**

按照例子1中的方式，求取协方差矩阵的逆：
$$\begin{aligned} p(x_1, x_2, x_3) &= p(x_1)p(x_3)p(x_2|x_1, x_3) \\ &= \frac{1}{Z_1}\exp\left(-\frac{x_1^2}{2\sigma_1^2}\right) \cdot \frac{1}{Z_3}\exp\left(-\frac{x_3^2}{2\sigma_3^2}\right) \cdot \frac{1}{Z_2}\exp\left(-\frac{(x_2 - w_1 x_1 - w_3 x_3)^2}{2\sigma_2^2}\right) \end{aligned} \qquad (18)$$

将变量整成向量形式：
$$p(x_1, x_2, x_3) = \frac{1}{Z}\exp\left(-\frac{1}{2}\begin{bmatrix} x_1 & x_2 & x_3 \end{bmatrix} \begin{bmatrix} \frac{1}{\sigma_1^2} + \frac{w_1^2}{\sigma_2^2} & -\frac{w_1}{\sigma_2^2} & \frac{w_1 w_3}{\sigma_2^2} \\ -\frac{w_1}{\sigma_2^2} & \frac{1}{\sigma_2^2} & -\frac{w_3}{\sigma_2^2} \\ \frac{w_1 w_3}{\sigma_2^2} & -\frac{w_3}{\sigma_2^2} & \frac{1}{\sigma_3^2} + \frac{w_3^2}{\sigma_2^2} \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \\ x_3 \end{bmatrix}\right) \qquad (19)$$

**样例2中的有趣现象**

从上面推导出的信息矩阵来看，

- 虽然x_1和x_3不相关，但是不说明他们的信息矩阵对应元素Λ_13为0。
- 恰恰信息矩阵中Λ_13 > 0，表示的是在变量x_2发生的条件下，变量x_1, x_3成负相关。
- 对应上面的例子即x_2为常数，如果x_1大，则x_3小。

样例的意义：非常有助于我们了解SLAM的信息矩阵H的组成。

疑问：如果我们移除变量，信息矩阵或协方差矩阵如何变化呢？

**Toy example 1中去除变量x_3协方差如何变化？**

利用协方差的计算公式可知，x_1, x_2计算协方差时跟x_3并无关系，所以就能得到去除x_3后的协方差矩阵：

原协方差矩阵：
$$\boldsymbol{\Sigma} = \begin{bmatrix} w_1^2\sigma_2^2 + \sigma_1^2 & w_1\sigma_2^2 & w_1 w_3\sigma_2^2 \\ w_1\sigma_2^2 & \sigma_2^2 & w_3\sigma_2^2 \\ w_1 w_3\sigma_2^2 & w_3\sigma_2^2 & w_3^2\sigma_2^2 + \sigma_3^2 \end{bmatrix} \qquad (20)$$

去除x_3后：
$$\boldsymbol{\Sigma}_2 = \begin{bmatrix} w_1^2\sigma_2^2 + \sigma_1^2 & w_1\sigma_2^2 \\ w_1\sigma_2^2 & \sigma_2^2 \end{bmatrix} \qquad (21)$$

**Toy example 1中去除变量x_3信息矩阵如何变化？**

同样，我们只需要把信息矩阵公式(16)中x_3对应的部分去掉就可以：

原信息矩阵：
$$\boldsymbol{\Sigma}^{-1} = \begin{bmatrix} \frac{1}{\sigma_1^2} & -\frac{w_1}{\sigma_1^2} & 0 \\ -\frac{w_1}{\sigma_1^2} & \frac{w_1^2}{\sigma_1^2} + \frac{1}{\sigma_2^2} + \frac{w_3^2}{\sigma_3^2} & -\frac{w_3}{\sigma_3^2} \\ 0 & -\frac{w_3}{\sigma_3^2} & \frac{1}{\sigma_3^2} \end{bmatrix} \qquad (22)$$

从而得到：
$$\boldsymbol{\Sigma}_2^{-1} = \begin{bmatrix} \frac{1}{\sigma_1^2} & -\frac{w_1}{\sigma_1^2} \\ -\frac{w_1}{\sigma_1^2} & \frac{w_1^2}{\sigma_1^2} + \frac{1}{\sigma_2^2} \end{bmatrix} \qquad (23)$$

是不是非常简单？但是问题在于：实际操作过程中并不会有这种颜色标记。这时，需要引入marginalization（边缘化）和Schur's complement（舒尔补）来解决这个问题。


## Section 2：舒尔补应用：边际概率，条件概率

### 舒尔补

**舒尔补的概念**

舒尔补定义：给定任意的矩阵块M，如下所示：
$$\mathbf{M} = \begin{bmatrix} \mathbf{A} & \mathbf{B} \\ \mathbf{C} & \mathbf{D} \end{bmatrix} \qquad (24)$$

- 如果矩阵块D是可逆的，则A − BD^(-1)C称之为D关于M的舒尔补。
- 如果矩阵块A是可逆的，则D − CA^(-1)B称之为A关于M的舒尔补。

更多定义参见Wiki: Schur Complement。

**舒尔补的来由**

将M矩阵变成上三角或者下三角形过程中，都会遇到舒尔补：
$$\begin{bmatrix} \mathbf{I} & \mathbf{0} \\ -\mathbf{C}\mathbf{A}^{-1} & \mathbf{I} \end{bmatrix} \begin{bmatrix} \mathbf{A} & \mathbf{B} \\ \mathbf{C} & \mathbf{D} \end{bmatrix} = \begin{bmatrix} \mathbf{A} & \mathbf{B} \\ \mathbf{0} & \boldsymbol{\Delta}_A \end{bmatrix}$$

$$\begin{bmatrix} \mathbf{A} & \mathbf{B} \\ \mathbf{C} & \mathbf{D} \end{bmatrix} \begin{bmatrix} \mathbf{I} & -\mathbf{A}^{-1}\mathbf{B} \\ \mathbf{0} & \mathbf{I} \end{bmatrix} = \begin{bmatrix} \mathbf{A} & \mathbf{0} \\ \mathbf{C} & \boldsymbol{\Delta}_A \end{bmatrix} \qquad (25)$$

其中：Δ_A = D − CA^(-1)B。联合起来，将M变形成对角形：
$$\begin{bmatrix} \mathbf{I} & \mathbf{0} \\ -\mathbf{C}\mathbf{A}^{-1} & \mathbf{I} \end{bmatrix} \begin{bmatrix} \mathbf{A} & \mathbf{B} \\ \mathbf{C} & \mathbf{D} \end{bmatrix} \begin{bmatrix} \mathbf{I} & -\mathbf{A}^{-1}\mathbf{B} \\ \mathbf{0} & \mathbf{I} \end{bmatrix} = \begin{bmatrix} \mathbf{A} & \mathbf{0} \\ \mathbf{0} & \boldsymbol{\Delta}_A \end{bmatrix} \qquad (26)$$

反过来，我们又能从对角形恢复成矩阵M：
$$\begin{bmatrix} \mathbf{I} & \mathbf{0} \\ \mathbf{C}\mathbf{A}^{-1} & \mathbf{I} \end{bmatrix} \begin{bmatrix} \mathbf{A} & \mathbf{0} \\ \mathbf{0} & \boldsymbol{\Delta}_A \end{bmatrix} \begin{bmatrix} \mathbf{I} & \mathbf{A}^{-1}\mathbf{B} \\ \mathbf{0} & \mathbf{I} \end{bmatrix} = \begin{bmatrix} \mathbf{A} & \mathbf{B} \\ \mathbf{C} & \mathbf{D} \end{bmatrix} \qquad (27)$$

**使用舒尔补分解的好处**

快速求解矩阵M的逆。矩阵M可写成：
$$\begin{bmatrix} \mathbf{A} & \mathbf{B} \\ \mathbf{C} & \mathbf{D} \end{bmatrix} = \begin{bmatrix} \mathbf{I} & \mathbf{0} \\ \mathbf{C}\mathbf{A}^{-1} & \mathbf{I} \end{bmatrix} \begin{bmatrix} \mathbf{A} & \mathbf{0} \\ \mathbf{0} & \boldsymbol{\Delta}_A \end{bmatrix} \begin{bmatrix} \mathbf{I} & \mathbf{A}^{-1}\mathbf{B} \\ \mathbf{0} & \mathbf{I} \end{bmatrix} \qquad (28)$$

由此可得矩阵M的逆：
$$\begin{bmatrix} \mathbf{A} & \mathbf{B} \\ \mathbf{C} & \mathbf{D} \end{bmatrix}^{-1} = \begin{bmatrix} \mathbf{I} & -\mathbf{A}^{-1}\mathbf{B} \\ \mathbf{0} & \mathbf{I} \end{bmatrix} \begin{bmatrix} \mathbf{A}^{-1} & \mathbf{0} \\ \mathbf{0} & \boldsymbol{\Delta}_A^{-1} \end{bmatrix} \begin{bmatrix} \mathbf{I} & \mathbf{0} \\ -\mathbf{C}\mathbf{A}^{-1} & \mathbf{I} \end{bmatrix} \qquad (29)$$

因为：
$$\begin{bmatrix} \mathbf{I} & -\mathbf{A}^{-1}\mathbf{B} \\ \mathbf{0} & \mathbf{I} \end{bmatrix} \begin{bmatrix} \mathbf{I} & \mathbf{A}^{-1}\mathbf{B} \\ \mathbf{0} & \mathbf{I} \end{bmatrix} = \mathbf{I} \qquad (30)$$


### 舒尔补与条件概率和边际概率

**舒尔补应用于多元高斯分布**

假设多元变量x服从高斯分布，且由两部分组成：x = [a; b]，变量之间构成的协方差矩阵为：
$$\mathbf{K} = \begin{bmatrix} \mathbf{A} & \mathbf{C}^\top \\ \mathbf{C} & \mathbf{D} \end{bmatrix}$$

其中A = cov(a,a), D = cov(b,b), C = cov(a,b)。由此变量x的概率分布为：
$$P(\mathbf{a}, \mathbf{b}) = P(\mathbf{a})P(\mathbf{b}|\mathbf{a}) \propto \exp\left(-\frac{1}{2}\begin{bmatrix} \mathbf{a} \\ \mathbf{b} \end{bmatrix}^\top \begin{bmatrix} \mathbf{A} & \mathbf{C}^\top \\ \mathbf{C} & \mathbf{D} \end{bmatrix}^{-1} \begin{bmatrix} \mathbf{a} \\ \mathbf{b} \end{bmatrix}\right) \qquad (31)$$

利用舒尔补一节公式(29)，对高斯分布进行分解，得：
$$\begin{aligned} P(\mathbf{a}, \mathbf{b}) &\propto \exp\left(-\frac{1}{2}\begin{bmatrix} \mathbf{a} \\ \mathbf{b} \end{bmatrix}^\top \begin{bmatrix} \mathbf{A} & \mathbf{C}^\top \\ \mathbf{C} & \mathbf{D} \end{bmatrix}^{-1} \begin{bmatrix} \mathbf{a} \\ \mathbf{b} \end{bmatrix}\right) \\ &\propto \exp\left(-\frac{1}{2}\mathbf{a}^\top\mathbf{A}^{-1}\mathbf{a}\right) \cdot \exp\left(-\frac{1}{2}(\mathbf{b} - \mathbf{C}\mathbf{A}^{-1}\mathbf{a})^\top\boldsymbol{\Delta}_A^{-1}(\mathbf{b} - \mathbf{C}\mathbf{A}^{-1}\mathbf{a})\right) \\ &\quad \underbrace{\qquad\qquad}_{p(\mathbf{a})} \quad \underbrace{\qquad\qquad\qquad\qquad\qquad}_{p(\mathbf{b}|\mathbf{a})} \end{aligned} \qquad (32)$$

这意味着我们能从多元高斯分布P(a,b)中分解得到边际概率p(a)和条件概率p(b|a)。

**关于P(a), P(b|a)的协方差矩阵**

P(a)的启示：
$$P(\mathbf{a}) = \int P(\mathbf{a}, \mathbf{b}) d\mathbf{b}$$
$$P(\mathbf{a}) \propto \exp\left(-\frac{1}{2}\mathbf{a}^\top\mathbf{A}^{-1}\mathbf{a}\right) \sim \mathcal{N}(\mathbf{0}, \mathbf{A}) \qquad (33)$$

启示：边际概率的协方差就是从联合分布中取对应的矩阵块就行了。

P(b|a)的启示：
$$P(\mathbf{b}|\mathbf{a}) \propto \exp\left(-\frac{1}{2}(\mathbf{b} - \mathbf{C}\mathbf{A}^{-1}\mathbf{a})^\top\boldsymbol{\Delta}_A^{-1}(\mathbf{b} - \mathbf{C}\mathbf{A}^{-1}\mathbf{a})\right) \qquad (34)$$

启示：P(b|a) ~ N(CA^(-1)a, Δ_A)。协方差变为a对应的舒尔补，均值也变了。

疑问三连：信息矩阵也是这样的吗？如果不是，P(a)的信息矩阵如何算？P(b|a)的呢？

**关于P(a), P(b|a)的信息矩阵**

为什么要讨论P(a), P(b|a)的信息矩阵？因为基于优化的SLAM问题中，我们往往直接操作的是信息矩阵，而不是协方差矩阵。所以，有必要知道边际概率、条件概率的信息矩阵是何形式。

P(a), P(b|a)的信息矩阵：假设我们已知信息矩阵：
$$\begin{bmatrix} \mathbf{A} & \mathbf{C}^\top \\ \mathbf{C} & \mathbf{D} \end{bmatrix}^{-1} = \begin{bmatrix} \boldsymbol{\Lambda}_{aa} & \boldsymbol{\Lambda}_{ab} \\ \boldsymbol{\Lambda}_{ba} & \boldsymbol{\Lambda}_{bb} \end{bmatrix} \qquad (35)$$

另外，由公式(29)可知，协方差矩阵各块和信息矩阵之间有：
$$\begin{bmatrix} \mathbf{A} & \mathbf{C}^\top \\ \mathbf{C} & \mathbf{D} \end{bmatrix}^{-1} = \begin{bmatrix} \mathbf{A}^{-1} + \mathbf{A}^{-1}\mathbf{C}^\top\boldsymbol{\Delta}_A^{-1}\mathbf{C}\mathbf{A}^{-1} & -\mathbf{A}^{-1}\mathbf{C}^\top\boldsymbol{\Delta}_A^{-1} \\ -\boldsymbol{\Delta}_A^{-1}\mathbf{C}\mathbf{A}^{-1} & \boldsymbol{\Delta}_A^{-1} \end{bmatrix} \triangleq \begin{bmatrix} \boldsymbol{\Lambda}_{aa} & \boldsymbol{\Lambda}_{ab} \\ \boldsymbol{\Lambda}_{ba} & \boldsymbol{\Lambda}_{bb} \end{bmatrix} \qquad (36)$$

由条件概率P(b|a)的协方差为Δ_A以及公式(36)，易得其信息矩阵为：
$$\boldsymbol{\Delta}_A^{-1} = \boldsymbol{\Lambda}_{bb} \qquad (37)$$

由边际概率P(a)的协方差为A以及公式(36)，易得其信息矩阵为：
$$\mathbf{A}^{-1} = \boldsymbol{\Lambda}_{aa} - \boldsymbol{\Lambda}_{ab}\boldsymbol{\Lambda}_{bb}^{-1}\boldsymbol{\Lambda}_{ba} \qquad (38)$$

**回顾样例**

回顾toy example 1中去除变量x_3的操作：从联合分布P(x_1, x_2, x_3)中marg掉变量x_3，即P(x_1, x_2)对应的信息矩阵可以用公式(38)得到。

$$\begin{aligned} \mathbf{K}^{-1} &= \boldsymbol{\Lambda}_{aa} - \boldsymbol{\Lambda}_{ab}\boldsymbol{\Lambda}_{bb}^{-1}\boldsymbol{\Lambda}_{ba} \\ &= \boldsymbol{\Lambda}_{aa} - \begin{bmatrix} 0 \\ -\frac{w_3}{\sigma_3^2} \end{bmatrix} \begin{bmatrix} \frac{w_3^2}{\sigma_3^2} \end{bmatrix}^{-1} \begin{bmatrix} 0 & -\frac{w_3}{\sigma_3^2} \end{bmatrix} \\ &= \boldsymbol{\Lambda}_{aa} - \begin{bmatrix} 0 & 0 \\ 0 & \frac{w_3^2}{\sigma_3^2} \end{bmatrix} = \begin{bmatrix} \frac{1}{\sigma_1^2} & -\frac{w_1}{\sigma_1^2} \\ -\frac{w_1}{\sigma_1^2} & \frac{w_1^2}{\sigma_1^2} + \frac{1}{\sigma_2^2} \end{bmatrix} \end{aligned} \qquad (39)$$


### 总结

边际概率对于协方差矩阵的操作是很容易的，但不好操作信息矩阵。条件概率恰好相反，对于信息矩阵容易操作，不好操作协方差矩阵。

表格总结如下（参考：Matthew R Walter, Ryan M Eustice, and John J Leonard. "Exactly sparse extended information filters for feature-based SLAM". IJRR, 2007）：

联合分布：
$$P(\mathbf{a}, \mathbf{b}) = \mathcal{N}\left(\begin{bmatrix} \boldsymbol{\mu}_a \\ \boldsymbol{\mu}_b \end{bmatrix}, \begin{bmatrix} \boldsymbol{\Sigma}_{aa} & \boldsymbol{\Sigma}_{ab} \\ \boldsymbol{\Sigma}_{ba} & \boldsymbol{\Sigma}_{bb} \end{bmatrix}\right) = \mathcal{N}^{-1}\left(\begin{bmatrix} \boldsymbol{\eta}_a \\ \boldsymbol{\eta}_b \end{bmatrix}, \begin{bmatrix} \boldsymbol{\Lambda}_{aa} & \boldsymbol{\Lambda}_{ab} \\ \boldsymbol{\Lambda}_{ba} & \boldsymbol{\Lambda}_{bb} \end{bmatrix}\right) \qquad (40)$$

| | 边际概率 p(a) = ∫ p(a,b) db | 条件概率 p(a|b) = p(a,b)/p(b) |
|---|---|---|
| **协方差矩阵** | μ = μ_a, Σ = Σ_aa | μ' = μ_a + Σ_ab Σ_bb^(-1)(b−μ_b), Σ' = Σ_aa − Σ_ab Σ_bb^(-1) Σ_ba |
| **信息矩阵** | η = η_a − Λ_ab Λ_bb^(-1) η_b, Λ = Λ_aa − Λ_ab Λ_bb^(-1) Λ_ba | η' = η_a − Λ_ab b, Λ' = Λ_aa |


## Section 3：滑动窗口算法

### 图优化基础

**最小二乘的图表示**

有如下最小二乘系统：
$$\boldsymbol{\xi} = \arg\min_{\boldsymbol{\xi}} \frac{1}{2}\sum_i \|\mathbf{r}_i\|_{\boldsymbol{\Sigma}_i}^2 \qquad (41)$$

toy example 3：
$$\boldsymbol{\xi} = \begin{bmatrix} \xi_1 \\ \xi_2 \\ \vdots \\ \xi_6 \end{bmatrix}, \quad \mathbf{r} = \begin{bmatrix} \mathbf{r}_{12} \\ \mathbf{r}_{13} \\ \mathbf{r}_{14} \\ \mathbf{r}_{15} \\ \mathbf{r}_{56} \end{bmatrix} \qquad (42)$$

对应的图模型：
- 圆圈（Vertex）：表示顶点，需要优化估计的变量。
- 边（Edge）：表示顶点之间构建的残差。有一元边（只连一个顶点），二元边，多元边...

**最小二乘问题信息矩阵的构成**

上述最小二乘问题，对应的高斯牛顿求解为：
$$\underbrace{\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J}}_{\mathbf{H} \text{ or } \boldsymbol{\Lambda}} \delta\boldsymbol{\xi} = \underbrace{-\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{r}}_{\mathbf{b}} \qquad (43)$$

注意，这里的Λ = Σ_new^(-1) ≠ Σ^(-1)。Λ反映的是求解的方差，而Σ^(-1)反映的是残差的方差。

另外，公式中的雅克比矩阵为：
$$\mathbf{J} = \frac{\partial\mathbf{r}}{\partial\boldsymbol{\xi}} = \begin{bmatrix} \frac{\partial\mathbf{r}_{12}}{\partial\boldsymbol{\xi}} \\ \frac{\partial\mathbf{r}_{13}}{\partial\boldsymbol{\xi}} \\ \frac{\partial\mathbf{r}_{14}}{\partial\boldsymbol{\xi}} \\ \frac{\partial\mathbf{r}_{15}}{\partial\boldsymbol{\xi}} \\ \frac{\partial\mathbf{r}_{56}}{\partial\boldsymbol{\xi}} \end{bmatrix} = \begin{bmatrix} \mathbf{J}_1 \\ \mathbf{J}_2 \\ \mathbf{J}_3 \\ \mathbf{J}_4 \\ \mathbf{J}_5 \end{bmatrix}, \quad \mathbf{J}^\top = \begin{bmatrix} \mathbf{J}_1^\top & \mathbf{J}_2^\top & \mathbf{J}_3^\top & \mathbf{J}_4^\top & \mathbf{J}_5^\top \end{bmatrix} \qquad (44)$$

矩阵乘法公式(43)可以写成连加：
$$\sum_{i=1}^{5} \mathbf{J}_i^\top\boldsymbol{\Sigma}_i^{-1}\mathbf{J}_i \delta\boldsymbol{\xi} = -\sum_{i=1}^{5} \mathbf{J}_i^\top\boldsymbol{\Sigma}_i^{-1}\mathbf{r}_i \qquad (45)$$

**信息矩阵的稀疏性**

雅克比矩阵、信息矩阵的稀疏性：由于每个残差只和某几个状态量有关，因此，雅克比矩阵求导时，无关项的雅克比为0。比如：
$$\mathbf{J}_2 = \frac{\partial\mathbf{r}_{13}}{\partial\boldsymbol{\xi}} = \begin{bmatrix} \frac{\partial\mathbf{r}_{13}}{\partial\xi_1} & 0 & \frac{\partial\mathbf{r}_{13}}{\partial\xi_3} & 0 & 0 & 0 \end{bmatrix}$$

$$\boldsymbol{\Lambda}_2 = \mathbf{J}_2^\top\boldsymbol{\Sigma}_2^{-1}\mathbf{J}_2 = \begin{bmatrix} \left(\frac{\partial\mathbf{r}_{13}}{\partial\xi_1}\right)^\top\boldsymbol{\Sigma}_2^{-1}\frac{\partial\mathbf{r}_{13}}{\partial\xi_1} & 0 & \left(\frac{\partial\mathbf{r}_{13}}{\partial\xi_1}\right)^\top\boldsymbol{\Sigma}_2^{-1}\frac{\partial\mathbf{r}_{13}}{\partial\xi_3} & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 & 0 & 0 \\ \left(\frac{\partial\mathbf{r}_{13}}{\partial\xi_3}\right)^\top\boldsymbol{\Sigma}_2^{-1}\frac{\partial\mathbf{r}_{13}}{\partial\xi_1} & 0 & \left(\frac{\partial\mathbf{r}_{13}}{\partial\xi_3}\right)^\top\boldsymbol{\Sigma}_2^{-1}\frac{\partial\mathbf{r}_{13}}{\partial\xi_3} & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 & 0 & 0 \end{bmatrix} \qquad (46)$$

同理，可以计算Λ_1, Λ_3, Λ_4, Λ_5，并且也是稀疏的。

**信息矩阵组装过程的可视化**

将五个残差的信息矩阵加起来，得到样例最终的信息矩阵Λ，可视化如下（此处原讲稿有图示）。


### 基于边际概率的滑动窗口算法

**为什么SLAM需要滑动窗口算法？**

- 随着VSLAM系统不断往新环境探索，就会有新的相机姿态以及看到新的环境特征，最小二乘残差就会越来越多，信息矩阵越来越大，计算量将不断增加。
- 为了保持优化变量的个数在一定范围内，需要使用滑动窗口算法动态增加或移除优化变量。

滑动窗口算法大致流程：
1. 增加新的变量进入最小二乘系统优化
2. 如果变量数目达到了一定的维度，则移除老的变量。
3. SLAM系统不断循环前面两步

疑问：怎么移除老的变量？直接丢弃这些变量吗？

**利用边际概率移除老的变量**

直接丢弃变量和对应的测量值，会损失信息。正确的做法是使用边际概率，将丢弃变量所携带的信息传递给剩余变量。

下图为toy example 3中使用边际概率移除变量ξ_1，信息矩阵的变化过程（此处原讲稿有图示）。

思考：如果是直接丢弃，信息矩阵如何变化？用边际概率来操作又会带来什么问题？

**Toy example 4**

如下图优化系统中，随着x_{t+1}的进入，变量x_t被移除。

marginalization会使得信息矩阵变稠密！原先条件独立的变量，可能变得相关。

参考：Matthew R Walter, Ryan M Eustice, and John J Leonard. "Exactly sparse extended information filters for feature-based SLAM". IJRR, 2007。


## Section 4：滑动窗口中的FEJ算法

### 滑动窗口算法的系统回顾及深入剖析

**Toy example 3再移除变量ξ_1后加入新变量**

- 新的变量ξ_7跟老的变量ξ_2之间存在观测信息，能构建残差r_27。
- 新残差加上之前marg留下的信息，构建新的最小二乘系统，对应的信息矩阵的变化如下图所示（此处原讲稿有图示）。

注意：ξ_2自身的信息矩阵由两部分组成，这会使得系统存在潜在风险。

**系统回顾toy example 3**

1. 在t ∈ [0, k]时刻，系统中状态量为ξ_i, i ∈ [1, 6]。第k'时刻，加入新的观测和状态量ξ_7。
2. 在第k时刻，最小二乘优化完以后，marg掉变量ξ_1。被marg的状态量记为x_m，剩余的变量ξ_i, i ∈ [2, 5]记为x_r。
3. marg发生以后，x_m所有的变量以及对应的测量将被丢弃。同时，这部分信息通过marg操作传递给了保留变量x_r。marg变量的信息跟ξ_6不相关。
4. 第k'时刻，加入新的状态量ξ_7（记作x_n）以及对应的观测，开始新一轮最小二乘优化。

图示说明：
- 红色为被marg变量以及测量约束。
- 绿色为跟marg变量有关的保留变量。
- 蓝色为和marg变量无关联的变量。

**marg发生后，留下的到底是什么信息？**

marg前，变量x_m以及对应测量S_m构建的最小二乘信息矩阵为：
$$\begin{aligned} \mathbf{b}_m(k) &= \begin{bmatrix} \mathbf{b}_{mm}(k) \\ \mathbf{b}_{mr}(k) \end{bmatrix} = -\sum_{(i,j)\in\mathcal{S}_m} \mathbf{J}_{ij}^\top(k)\boldsymbol{\Sigma}_{ij}^{-1}\mathbf{r}_{ij} \\ \boldsymbol{\Lambda}_m(k) &= \begin{bmatrix} \boldsymbol{\Lambda}_{mm}(k) & \boldsymbol{\Lambda}_{mr}(k) \\ \boldsymbol{\Lambda}_{rm}(k) & \boldsymbol{\Lambda}_{rr}(k) \end{bmatrix} = \sum_{(i,j)\in\mathcal{S}_m} \mathbf{J}_{ij}^\top(k)\boldsymbol{\Sigma}_{ij}^{-1}\mathbf{J}_{ij}(k) \end{aligned} \qquad (47)$$

marg后，变量x_m的测量信息传递给了变量x_r：
$$\begin{aligned} \mathbf{b}_p(k) &= \mathbf{b}_{mr}(k) - \boldsymbol{\Lambda}_{rm}(k)\boldsymbol{\Lambda}_{mm}^{-1}(k)\mathbf{b}_{mm}(k) \\ \boldsymbol{\Lambda}_p(k) &= \boldsymbol{\Lambda}_{rr}(k) - \boldsymbol{\Lambda}_{rm}(k)\boldsymbol{\Lambda}_{mm}^{-1}(k)\boldsymbol{\Lambda}_{mr}(k) \end{aligned} \qquad (48)$$

下标p表示prior。即这些信息将构建一个关于x_r的先验信息。

我们可以从b_p(k), Λ_p(k)中反解出一个残差r_p(k)和对应的雅克比矩阵J_p(k)。需要注意的是，随着变量x_r(k)的后续不断优化变化，残差r_p(k)或者b_p(k)也将跟着变化，但雅克比J_p(k)则固定不变了。

**新测量信息和旧测量信息构建新的系统**

在k'时刻，新残差r_27和先验信息b_p(k), Λ_p(k)以及残差r_56构建新的最小二乘问题：
$$\begin{aligned} \mathbf{b}(k') &= \boldsymbol{\Pi}^\top\mathbf{b}_p(k) - \sum_{(i,j)\in\mathcal{S}_a(k')} \mathbf{J}_{ij}^\top(k')\boldsymbol{\Sigma}_{ij}^{-1}\mathbf{r}_{ij} \\ \boldsymbol{\Lambda}(k') &= \boldsymbol{\Pi}^\top\boldsymbol{\Lambda}_p(k)\boldsymbol{\Pi} + \sum_{(i,j)\in\mathcal{S}_a(k')} \mathbf{J}_{ij}^\top(k')\boldsymbol{\Sigma}_{ij}^{-1}\mathbf{J}_{ij}(k') \end{aligned} \qquad (49)$$

其中Π = [I_{dim x_r} 0]用来将矩阵的维度进行扩张。S_a用来表示除被marg掉的测量以外的其他测量，如r_56, r_27。

**出现的问题**

- 由于被marg的变量以及对应的测量已被丢弃，先验信息Λ_p(k)中关于x_r的雅克比在后续求解中没法更新。
- 但x_r中的部分变量还跟其他残差有联系，如ξ_2, ξ_5。这些残差如r_27对ξ_2的雅克比会随着ξ_2的迭代更新而不断在最新的线性化点处计算。

**信息矩阵的零空间变化**

滑动窗口算法导致的问题：滑动窗口算法优化的时候，信息矩阵如公式(49)变成了两部分，且这两部分计算雅克比时的线性化点不同。这可能会导致信息矩阵的零空间发生变化，从而在求解时引入错误信息。

比如：求解单目SLAM进行Bundle Adjustment优化时，问题对应的信息矩阵Λ不满秩，对应的零空间为N，用高斯牛顿求解时有：
$$\begin{aligned} \boldsymbol{\Lambda}\delta\mathbf{x} &= \mathbf{b} \\ \boldsymbol{\Lambda}\delta\mathbf{x} + \mathbf{N}\delta\mathbf{x} &= \mathbf{b} \end{aligned} \qquad (50)$$

增量δx在零空间维度下变化，并不会改变我们的残差。这意味着系统可以有多个满足最小化损失函数的解x。

多个解的问题，变成了一个确定解。不可观的变量，变成了可观的。


### 系统可观性

**可观性的一种定义**

对于测量系统z = h(θ) + ε，其中z ∈ R^n为测量值，θ ∈ R^d为系统状态量，ε为测量噪声向量。h(·)是个非线性函数，将状态量映射成测量。对于理想数据，如果以下条件成立，则系统状态量θ可观：
$$\forall\boldsymbol{\theta}, \forall\boldsymbol{\theta}' \in \mathbb{R}^d, \boldsymbol{\theta} \neq \boldsymbol{\theta}' \Rightarrow h(\boldsymbol{\theta}) \neq h(\boldsymbol{\theta}') \qquad (51)$$

更多定义见论文：Claude Jauffret. "Observability and Fisher information matrix in nonlinear regression". IEEE Transactions on Aerospace and Electronic Systems, 2007.

对于SLAM系统而言（如单目VO），当我们改变状态量时，测量不变意味着损失函数不会改变，更意味着求解最小二乘时对应的信息矩阵Λ存在着零空间。

单目SLAM系统7自由度不可观：6自由度姿态 + 尺度。

单目+IMU系统是4自由度不可观：yaw角 + 3自由度位置不可观。roll和pitch由于重力的存在而可观，尺度因子由于加速度计的存在而可观。


### 滑动窗口算法中存在的问题以及FEJ算法

**滑动窗口中的问题**

滑动窗口算法中，对于同一个变量，不同残差对其计算雅克比矩阵时线性化点可能不一致，导致信息矩阵可以分成两部分，相当于在信息矩阵中多加了一些信息，使得其零空间出现了变化。

**解决办法：First Estimated Jacobian（FEJ）**

FEJ算法：不同残差对同一个状态求雅克比时，线性化点必须一致。这样就能避免零空间退化而使得不可观变量变得可观。

论文推荐：Tue-Cuong Dong-Si and Anastasios I Mourikis. "Consistency analysis for sliding-window visual odometry". 2012 IEEE International Conference on Robotics and Automation, pp. 5202–5209.

比如：toy example 3中计算r_27对ξ_2的雅克比时，ξ_2的线性化点必须和r_12对其求导时一致。

FEJ的核心思想：采用estimation from the first time——位姿采用propagated值而非updated值，landmark使用第一次估计值。这样，虽然线性化点离真值的误差可能相对更大，但能保证能观性矩阵的性质和"理想"系统一样。
