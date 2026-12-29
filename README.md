# 直流电机闭环调速实验台

用 Python 把自动控制原理中的建模、PID 和时域指标，做成一个可运行、可复现、能讲清楚的实验项目。

> 项目状态：学习进行中（2026-12-29）。第 1 周里程碑 [`v0.1.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.1.0) 已发布；当前代码版本 `0.2.0`（W2/W3）：离散 PID 闭环、自动时域指标和 P/PI/PID 对比已实现并通过测试，发布记录见 [Releases](https://github.com/htr206/dc-motor-control-lab/releases)。**已完成**：环境与骨架、一阶电机模型、精确 ZOH 离散、开环阶跃图与 CSV、离散 PID 与闭环仿真、限幅/anti-windup 核心、自动时域指标、P/PI/PID 对比图与表、113 项 pytest 测试。**尚未完成**：限幅/anti-windup 正式对照图、负载扰动实验、采样/参数摄动实验、GitHub Actions、`docs/report.md` 和 `v1.0.0` Release。下面未勾选的“计划做”条目都还没有实现。

## 问题定义

在电枢电压受限、存在负载转矩扰动的情况下，设计并比较离散 PID 控制器，使直流电机转速能够较快、平稳地跟踪阶跃给定，并在负载扰动后恢复到给定值。

本项目不把“PID 调参”当作终点，而是走完一条可检查的链路：**模型与假设 → 控制器 → 时域指标 → 对比实验 → 可复现证据**。所有参数都标为教学用标称参数，不冒充实测数据。

## 系统输入与输出

| 类别 | 符号 | 含义 | 单位 | 说明 |
|---|---|---|---|---|
| 控制输入（操纵变量） | u(t) | 电枢电压 | V | 由控制器给出，实际施加前限幅在 ±U_max |
| 被控输出 | ω(t) | 电机转速 | rad/s | 反馈量；展示时可换算为 n = 30ω/π (rpm) |
| 外部扰动 | T_L(t) | 负载转矩 | N·m | 在负载扰动实验中按阶跃形式加入 |
| 转速给定 | r(t) | 目标转速 | rad/s | 已实现从初始值到目标值的恒值阶跃 |

采用的一阶模型为：

```text
G(s) = Ω(s)/U(s) = K / (τs + 1)
```

- K：稳态增益，单位 (rad/s)/V；τ：时间常数，单位 s。
- 假设：忽略电枢电感，转速工作点附近线性化，磁路不饱和；这是教学用简化模型，适用范围、物理参数来源与推导见 [docs/model.md](docs/model.md)。
- 已确定的标称参数：K = 20 (rad/s)/V，τ = 0.25 s，U_max = 12 V，负载系数 K_L = 200 (rad/s)/(N·m)。
- 闭环基线（W2/W3 已确定）：目标转速 `r = 120 rad/s`，采样周期 `T_s = 0.01 s`，`Kp = 1.0 V/(rad/s)`、`Ki = 5.0 V/rad`、`Kd = 0.002 V·s²/rad`，输出限幅 `±12 V`，条件积分 anti-windup 开启。它们是小范围对比后的教学用候选，不是唯一解或全局最优；单位、整定依据与局限见 [docs/controller.md](docs/controller.md)。

**约束**：电压限幅 |u| ≤ U_max；控制器按固定采样周期 T_s 离散执行；模型只在上述简化假设与工作点附近成立。

**评价指标**：上升时间（10–90%）、超调量、调节时间（2% 误差带）、稳态误差、负载扰动后的最大跌落与恢复时间。定义和边界条件先写清，再用自动计算而不是目测；实现与测试见 `src/dc_motor_lab/metrics.py` 和 [docs/controller.md](docs/controller.md)。

### 已完成：开环阶跃验证（u = 6 V）

![一阶直流电机开环阶跃响应](results/open_loop_step.png)

- 理论稳态 `K·u = 120 rad/s`（约 1146 rpm）；仿真到 `6τ = 1.5 s` 时为 119.703 rad/s（99.752%）。
- 在 `t = τ = 0.25 s` 处为 75.854 rad/s，即理论终值的 63.212%。
- 图和 CSV 可由 `python -m dc_motor_lab open-loop` 重新生成；模型假设、参数推导和数值校验见 [docs/model.md](docs/model.md)。

### 已完成：离散 PID 闭环与 P/PI/PID 对比

条件：`r = 120 rad/s`、`Ts = 0.01 s`、电压限幅 `±12 V`、anti-windup 开启；P、PI、PID 使用相同的 `Kp = 1`、`Ki = 5`，只有 PID 的 `Kd = 0.002` 非零。

![P/PI/PID 闭环阶跃对比](results/controller_step_comparison.png)

| 控制器 | Kp | Ki | Kd | 上升时间 (s) | 超调量 (%) | 调节时间 (s) | 稳态误差 (rad/s) | 稳态误差 (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| P | 1.0 | 0 | 0 | 0.137 | 0.00 | n/a | 5.714 | 4.76 |
| PI | 1.0 | 5.0 | 0 | 0.137 | 0.00 | 0.336 | 0.000 | 0.00 |
| PID | 1.0 | 5.0 | 0.002 | 0.137 | 0.00 | 0.310 | 0.000 | 0.00 |

- **P 的稳态误差不是“调参没调好”**：`y = K·Kp·(r - y)` 给出 `120 × 20/21 = 114.286 rad/s`；它始终没进入 ±2% 带，所以调节时间写 `n/a`。
- **积分消除恒定误差**：PI/PID 的尾部误差约 0；积分饱和的风险由 anti-windup 处理（核心与单元测试已实现，正式对照图在 W4 补上）。
- **本对象上 D 的收益有限**：`Kd = 0.002` 只把调节时间从 0.336 s 缩短到 0.310 s（约 8%），曲线几乎重合。对一阶、无噪声、无延迟的理想对象，不能把 PID 说成全面胜出；微分对噪声的敏感性留待采样/噪声实验展示。
- 默认 PID 的转速与电压轨迹见 [results/closed_loop_step.png](results/closed_loop_step.png)；原始数据由 `closed-loop` / `compare-controllers` 命令生成到 `results/`。实现、指标定义、整定依据与更多局限见 [docs/controller.md](docs/controller.md)。

## 范围与非目标

### v1.0 计划做

- [x] 一阶直流电机模型：参数文档、精确 ZOH 离散、开环阶跃验证（终值、63.2% 时刻）与图/CSV。
- [x] 离散 PID：P / PI / PID 对比；微分作用放在测量值上，避免给定突变时产生微分冲击。
- [ ] 电压限幅，以及开启 / 关闭抗积分饱和（anti-windup）的对比。
- [ ] 负载转矩扰动实验与恢复性能评价。
- [x] 自动计算上升时间、超调量、调节时间、稳态误差、扰动恢复时间，并用测试验证算法。
- [ ] 至少 5 组可复现图或表：开环阶跃、P/PI/PID 对比、限幅与 anti-windup 前后、负载扰动、采样周期或参数摄动（二选一）。
- [ ] `pytest` 自动化测试和 GitHub Actions CI。
- [ ] README、`docs/report.md`、`v1.0.0` Release 与可复现说明。

### 明确不做（v1.0 之前）

- **真实电机 / 硬件在环实测**：目前没有硬件条件；纯仿真更适合在 8 周内做出完整闭环。
- **二阶电学—机械模型、状态观测器、ROS**：先吃透一阶对象和离散控制；这些留作 v1.0 之后的扩展，不纳入主线。
- **电机非线性细节**（磁饱和、齿槽、摩擦、死区等）和**参数辨识**：会明显扩大范围，v1.0 只用教学标称参数。
- **强化学习、自适应控制、交互式前端（Streamlit 等）**：不是本项目的核心问题；有余力时作为 P1 选做。
- **把计划写成已完成的成果**：没有跑出的数据、图或结论不会放进 README。

## v1.0 完成标准

| # | 完成标准 | 验收证据 |
|---|---|---|
| 1 | 在一台干净环境上按 README 从 clone 开始能完成安装、运行仿真、重新生成全部图/表 | README 里可照抄的命令；一次干净目录复现记录 |
| 2 | 开环模型正确：阶跃终值等于 K·u，误差在约定容差内；一个时间常数处达到约 63.2% | 模型测试 + 开环响应图；参数表含单位与假设 |
| 3 | P/PI/PID 闭环对比可复现，指标表自动生成上升时间、超调量、调节时间（2% 误差带）、稳态误差 | `results/` 下的图/表；指标算法测试 |
| 4 | 限幅与 anti-windup 有开启/关闭对照，能说明差异；负载扰动下给出恢复时间 | 对应对比图、条件说明与结论 |
| 5 | 至少完成采样周期对比或 K/τ 参数摄动对比之一，并指出变差或失稳的边界 | 对比图/表与实验条件 |
| 6 | `pytest` 全部通过，GitHub Actions 在 `main` 上显示绿色 | 测试输出与 Actions 运行记录 |
| 7 | README 能让陌生人在 3 分钟内明白问题、方法、结果和局限；`docs/report.md` 写明假设、参数来源、实验条件、结果和不足 | README、报告、`v1.0.0` Release Notes |
| 8 | 能不看稿讲清项目 3 分钟，并回答“为什么一阶、Kp/积分/微分各有什么代价、积分饱和是什么”等追问 | 讲解提纲 / 复盘记录 |

> 目标：在证据齐全后打 `v1.0.0` 标签并发布 Release。若某项实验没有达到理想效果，会如实报告并解释，而不是改图或挑数据。

## 当前已经有的

截至 2026-12-29，仓库里已有：

- Python 虚拟环境和项目包骨架，以及本地 Git 仓库、远端 `origin`。
- `FirstOrderMotor` 和默认标称对象 `NOMINAL_MOTOR`（参数：K = 20、τ = 0.25 s、U_max = 12 V、K_L = 200），含解析开环阶跃和精确 ZOH 离散递推（`src/dc_motor_lab/model.py`）。
- 开环实验命令 `python -m dc_motor_lab open-loop`，以及它生成的 `results/open_loop_step.png`、`results/open_loop_step.csv`。
- 离散 PID 控制器（位置式、微分作用在测量值、对称输出限幅、条件积分 anti-windup）、精确 ZOH 闭环仿真和自动时域指标（`control.py`、`closed_loop.py`、`metrics.py`）。
- 闭环命令 `python -m dc_motor_lab closed-loop` 和 P/PI/PID 对比命令 `python -m dc_motor_lab compare-controllers`，以及 `results/closed_loop_step.png/.csv`、`results/controller_step_comparison.png`、`results/controller_step_metrics.csv`。
- 模型推导、假设与参数来源：[docs/model.md](docs/model.md)。
- 控制实现、指标定义、整定依据与 P/PI/PID 结果讨论：[docs/controller.md](docs/controller.md)。
- 113 项 pytest 测试，覆盖模型、开环/闭环实验、控制器、指标、CSV 和命令行；全部通过。
- 第 1 周的建模 Issue `#1`、范围文档 Issue `#2`，以及 W2/W3 的闭环 Issue `#4`。

**还没有**：限幅/anti-windup 的正式对照图与结论、负载扰动实验、采样/参数摄动实验、GitHub Actions、`docs/report.md` 和 `v1.0.0` Release。上面“计划做”中未勾选的条目都还没有完成。

## 技术栈

Python 3.13 · NumPy · Matplotlib · pytest · Git / GitHub

## 本地运行

在项目根目录打开 PowerShell。查看版本（也是不带参数时的默认输出）：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab
```

重跑开环阶跃实验，重新生成图和 CSV：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab open-loop
```

运行默认 PID 闭环阶跃（`results/closed_loop_step.*`）：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab closed-loop
```

重跑 P/PI/PID 对比（`results/controller_step_comparison.png` 与 `controller_step_metrics.csv`）：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab compare-controllers
```

运行全部测试：

```powershell
.\.venv\Scripts\python.exe -m pytest -q
```

版本输出应为：

```text
dc-motor-control-lab 0.2.0
```

## 说明

- 本项目是个人自学仿真项目，不含硬件实测。
- 电机参数明确标为教学用标称参数，不冒充实测数据；来源和假设见 [docs/model.md](docs/model.md)。
- 离散 PID、指标定义、整定依据与局限见 [docs/controller.md](docs/controller.md)。
- 后续实验结果会由仓库中的脚本生成，不手工编造数值。
