# ch4 Homework Solution

## 1. 作业目标

本题要求补全单目 BA 信息矩阵 `H` 的缺失块计算，并验证 `H` 的零空间维度是否为 7。

验收标准：奇异值分解结果中最后 7 个奇异值接近 0。

---

## 2. 代码补全与框架优化

修改文件：`ch4_sliding_window_theory/hw/codes/hessian_nullspace_test.cpp`

### 2.1 缺失信息矩阵块补全

对每条重投影残差，Jacobian 按变量分为：

- `jacobian_Ti`：对位姿（6 维）
- `jacobian_Pj`：对路标点（3 维）

Hessian 块累加规则：

- pose-pose: `J_t^T J_t`
- point-point: `J_p^T J_p`
- pose-point: `J_t^T J_p`
- point-pose: `J_p^T J_t`

补全后的关键代码如下：

```cpp
// Pose-pose block.
H.block(pose_offset, pose_offset, kPoseDim, kPoseDim) += jacobian_Ti.transpose() * jacobian_Ti;
// Point-point block.
H.block(point_offset, point_offset, kPointDim, kPointDim) += jacobian_Pj.transpose() * jacobian_Pj;
// Pose-point and point-pose blocks.
H.block(pose_offset, point_offset, kPoseDim, kPointDim) += jacobian_Ti.transpose() * jacobian_Pj;
H.block(point_offset, pose_offset, kPointDim, kPoseDim) += jacobian_Pj.transpose() * jacobian_Ti;
```

### 2.2 原有代码框架优化

为了让代码更清晰、可复现，本次进行了结构化重构：

1. **函数拆分**
   - `BuildCameraTrajectory(...)`
   - `BuildMonocularBAHessian(...)`
   - `PrintSingularValues(...)`

2. **参数常量化**
   - `kPoseNums`、`kFeatureNums`、`kPoseDim`、`kPointDim`、`kFx`、`kFy`

3. **随机数固定种子**
   - 使用 `std::default_random_engine generator(42)`，确保每次实验一致。

4. **输出可读性提升**
   - 打印完整奇异值，同时单独打印最后 7 个奇异值。

---

## 3. CMake 构建补充

新增文件：

- `ch4_sliding_window_theory/hw/codes/CMakeLists.txt`
- `ch4_sliding_window_theory/hw/scripts/run_hw4_hessian.sh`

`CMakeLists.txt` 完成了：

- C++17 标准设置
- `Eigen3` 依赖查找与链接
- 可执行程序 `hessian_nullspace_test` 构建

---

## 4. 运行命令（实际执行）

一键脚本：

```bash
cd ch4_sliding_window_theory/hw/scripts
./run_hw4_hessian.sh
```

脚本行为：

1. CMake configure
2. CMake build
3. 运行 `hessian_nullspace_test`
4. 输出保存到 `ch4_sliding_window_theory/hw/results/hessian_singular_values.txt`

---

## 5. 实际运行结果与结论

结果文件：`ch4_sliding_window_theory/hw/results/hessian_singular_values.txt`

其中最后 7 个奇异值为：

```text
9.21135698313e-17 2.99663556193e-17 2.98354633509e-17 2.85719444285e-17 2.80077874132e-17 1.91250985522e-17 1.55932795388e-18
```

这些值都接近 0，可判定零空间维度为 7，符合单目系统理论预期（7 自由度规范不确定性：全局平移 3 + 全局旋转 3 + 全局尺度 1）。

---

## 6. 本次作业新增/修改文件

- `ch4_sliding_window_theory/hw/codes/hessian_nullspace_test.cpp`
- `ch4_sliding_window_theory/hw/codes/CMakeLists.txt`
- `ch4_sliding_window_theory/hw/scripts/run_hw4_hessian.sh`
- `ch4_sliding_window_theory/hw/results/hessian_singular_values.txt`
- `ch4_sliding_window_theory/hw/Solution.md`
