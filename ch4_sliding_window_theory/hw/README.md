# ch4 Homework

本文件仅包含作业说明，解答请写入 `ch4_sliding_window_theory/hw/Solution.md`。

## 作业主题

补全单目 Bundle Adjustment（BA）信息矩阵（Hessian）构建代码，并验证其零空间维度。

已知正确现象为：信息矩阵奇异值的最后 7 维接近于 0，表示系统存在 7 维不可观自由度。

---

## 已提供文件

- `ch4_sliding_window_theory/hw/codes/hessian_nullspace_test.cpp`

该程序会：

- 生成一组相机位姿（10 个 pose）
- 生成一组三维特征点（20 个 point）
- 构建单目重投影残差对应的雅可比
- 组装信息矩阵 `H`
- 输出 `H` 的奇异值

---

## 任务要求

请在 `hessian_nullspace_test.cpp` 中补全以下信息矩阵块（对应代码中注释位置）：

1. 特征点-特征点块（point-point block）
2. 位姿-特征点块（pose-point block）

说明：

- 已有位姿-位姿块（pose-pose block）和特征点-位姿块（point-pose block）部分代码。
- 你需要根据雅可比块乘法规则，把缺失项补齐，使 `H` 的块结构完整且对称。

---

## 验收标准

程序运行后，奇异值结果应满足：

- 最后 7 个奇异值明显小于其余奇异值（接近 0）
- 可以据此判断零空间维度为 7

建议在 `Solution.md` 中给出：

- 关键奇异值输出（可截图或粘贴日志）
- 你对“为什么是 7 维零空间”的简要解释

---

## 编译与运行（示例）

你可以在 `hw/codes` 下直接编译运行，示例命令如下：

```bash
g++ -std=c++17 hessian_nullspace_test.cpp -O2 -I /opt/homebrew/include/eigen3 -o hessian_test
./hessian_test
```

如果本机 Eigen 路径不同，请按实际环境修改 `-I` 参数。

---

## 提交内容

请按以下结构组织作业：

- `hw/README.md`：作业题目与要求（本文件）
- `hw/Solution.md`：你的解题说明与结果分析
- `hw/codes/`：可运行代码
- `hw/results/`：程序输出日志（建议保存一次真实运行结果）

---

## 注意事项

- 不要在 `README.md` 中写最终答案或完整解法。
- 保持代码可编译、可复现，输出基于真实运行结果。
- 代码中的注释、日志、打印信息使用英文。