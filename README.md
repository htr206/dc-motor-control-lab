# 直流电机闭环调速实验台

用 Python 把自动控制原理中的建模、PID 和时域指标，做成一个可运行、可复现、能讲清楚的实验项目。

> 项目状态：学习进行中（2026-12-29）。第 1 周里程碑 [`v0.1.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.1.0) 已发布；W2/W3 里程碑 [`v0.2.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.2.0) 已发布：离散 PID 闭环、自动时域指标和 P/PI/PID 对比已实现并通过测试；W4 里程碑 [`v0.4.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.4.0) 已发布：电压限幅/anti-windup 对照、负载扰动恢复与 123 项本地测试已就绪；W5 里程碑 [`v0.5.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.5.0) 已发布：采样周期与一拍测量延迟对照、尾窗峰峰值诊断、调节时间双样本口径（Issue #9）与 154 项本地测试；W6 里程碑 [`v0.9.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.9.0) 已发布：K/τ 参数摄动 45 点网格、固定增益下的鲁棒性边界与 2 拍振荡/抽样别名诊断、`parameter-sweep` 命令与 **179 项本地测试**。**已完成**：环境与骨架、一阶电机模型、精确 ZOH 离散、开环阶跃图与 CSV、离散 PID 与闭环仿真、自动时域指标、P/PI/PID 对比图与表、限幅/anti-windup 正式对照图与表、负载扰动恢复实验、采样周期/一拍延迟实验、调节时间指标修复、K/τ 参数摄动（W6）与 179 项本地 pytest 测试。**尚未完成**：测量噪声/编码器量化、GitHub Actions（`workflow` scope 未获授权，远端 CI 未配置/验证）、`docs/report.md` 和 `v1.0.0` Release。下面未勾选的“计划做”条目都还没有实现。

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
- **积分消除恒定误差**：PI/PID 的尾部误差约 0；积分饱和的风险由 anti-windup 处理，正式对照见下面的 W4 小节与 [docs/engineering.md](docs/engineering.md)。
- **本对象上 D 的收益有限**：`Kd = 0.002` 只把调节时间从 0.336 s 缩短到 0.310 s（约 8%），曲线几乎重合。对一阶、无噪声、无延迟的理想对象，不能把 PID 说成全面胜出；微分对噪声的敏感性留待采样/噪声实验展示。
- 默认 PID 的转速与电压轨迹见 [results/closed_loop_step.png](results/closed_loop_step.png)；原始数据由 `closed-loop` / `compare-controllers` 命令生成到 `results/`。实现、指标定义、整定依据与更多局限见 [docs/controller.md](docs/controller.md)。

### 已完成：电压限幅与 anti-windup 对照

条件：`r = 120 rad/s`、`Ts = 0.01 s`、PID 增益 `Kp = 1`、`Ki = 5`、`Kd = 0.002`，仿真 4 s。三个案例只在限幅/anti-windup 上不同：无限幅参考、`±12 V` 限幅关 AW、`±12 V` 限幅开 AW。**无限幅参考首拍需要 126 V，只是理想对照，不是真实电机条件。**

![电压限幅与 anti-windup 对照](results/saturation_antiwindup.png)

| 案例 | 限幅 / AW | 上升时间 (s) | 超调 (%) | 调节时间 (s) | 峰值需求 / 施加 (V) | 饱和时长 (s) |
|---|---|---:|---:|---:|---:|---:|
| `unlimited`（理想参考） | 无 / n/a | 0.023 | 1.51 | 0.030 | 126.0 / 126.0 | 0.000 |
| `limited_no_aw` | ±12 V / 关 | 0.137 | 27.64 | 0.798 | 126.0 / 12.0 | 0.250 |
| `limited_aw` | ±12 V / 开 | 0.137 | 0.00 | 0.310 | 120.0 / 12.0 | 0.150 |

- **限幅先改变动态，AW 再修正积分**：无限幅参考上升只需 0.023 s；限幅到 12 V 后两例上升时间都是 0.137 s（都靠 12 V 升速）。关 AW 时积分在饱和期间继续累积，转速峰值冲高到 153.2 rad/s（超调 27.64%），0.798 s 才回到 ±2% 带；开 AW 后同一限幅下超调为 0，峰值 120.0 rad/s，调节时间 0.310 s。
- **0.20 s 的机制证据**：关 AW 时转速已达 132.16 rad/s（超过给定 120），限幅前需求仍有 34.88 V，实际仍被顶在 12 V；开 AW 时转速 115.77 rad/s，需求已降到 6.09 V，早已退出饱和。关/开 AW 的饱和时长分别为 0.250 s / 0.150 s（25 / 15 个 10 ms 样本）。
- **不是“AW 比无限幅更好”**：AW 只是在 12 V 限制下把响应从严重超调拉回无超调；0.310 s 的调节时间仍远大于无限幅参考的 0.030 s，这是执行器限幅的代价。三种案例的尾部稳态误差都约 0。
- 完整条件、机制解释、指标口径与复现见 [docs/engineering.md](docs/engineering.md)；数据见 `results/saturation_antiwindup_metrics.csv`，命令为 `python -m dc_motor_lab anti-windup`。

### 已完成：负载扰动下的恢复（P/PI/PID）

条件：`r = 120 rad/s`、`Ts = 0.01 s`、仿真 5 s、`±12 V` 限幅、anti-windup 开启；在 `t = 2.0 s` 起施加 `+0.4 N·m` 并保持到结束。P、PI、PID 沿用上面的基线增益。尾部稳态误差取 4.5–5.0 s 的均值。

![负载阶跃下的 P/PI/PID 恢复对比](results/load_disturbance.png)

| 控制器 | 最大跌落 (rad/s) | 最大跌落 (%) | 恢复时间 (s) | 尾部稳态误差 (rad/s) | 尾部稳态误差 (%) |
|---|---:|---:|---:|---:|---:|
| P | 9.524 | 7.94 | n/a | 9.524 | 7.94 |
| PI | 3.568 | 2.97 | 0.108 | 0.000 | 0.00 |
| PID | 3.446 | 2.87 | 0.112 | 0.000 | 0.00 |

- **最大跌落按 `r − 扰动后最低转速` 定义，包含 P 原有的误差**：P 在扰动前稳态就是 114.286 rad/s（少 5.714 rad/s，4.76%）；负载让它再跌 3.810 rad/s 到 110.476 rad/s。P 没有积分，无法消除恒值负载误差，所以恢复时间 `n/a`、尾部误差 7.94%；不能把 9.524 rad/s 全归因于这次扰动。
- **PI/PID 消除稳态误差**：二者把电压从约 6 V 抬到约 10 V，使 `20×10 − 200×0.4 = 120 rad/s`；最大跌落约 3.57 / 3.45 rad/s，均在约 0.11 s 内回到 ±2% 带。负载窗口内峰值施加电压约 10.04 V，低于 12 V；启动段的饱和不在图中窗口内。
- **D 的收益有限，不写成全面胜出**：同一 Kp、Ki 下加 `Kd = 0.002`，最大跌落只少 0.122 rad/s（约 3.4%），恢复时间反而慢 3.4 ms（0.108 → 0.112 s）。PI 与 PID 曲线几乎重合。
- 0.4 N·m 的稳态所需电压为 `(120 + 80)/20 = 10 V`，留有 2 V 限幅裕量；它是教学用扰动幅值，不是稳定性边界。完整推导、0.6 N·m 的探索性观察与局限见 [docs/engineering.md](docs/engineering.md)；数据见 `results/load_disturbance_metrics.csv`、`results/load_disturbance_traces.csv`，命令为 `python -m dc_motor_lab load-disturbance`。

### 已完成：采样周期与一拍测量延迟（W5）

条件：`r = 120 rad/s`、`Kp = 1`、`Ki = 5`、`Kd = 0.002`、`±12 V`、anti-windup 开启、空载、`ω[0] = 0`，每个案例仿真 **8 s**。固定同一组增益，`Ts` 取 `0.01 / 0.02 / 0.025 / 0.05 / 0.1 s`，每个 Ts 比较 **0 拍与 1 拍测量延迟**（一拍的实际延迟就是 `Ts`，不是固定 10 ms）。**没有对每个 Ts 重新整定**；`Ts` 变化同时改变 ZOH、离散积分与微分，因此这是固定整定下数字实现的影响，不是最优设计比较。

![采样周期与一拍测量延迟对照](results/sampling_delay.png)

| Ts (s) | 延迟 (拍) | 实际延迟 (ms) | 调节时间 (s) | 超调 (%) | 稳态误差 (rad/s) | 尾窗峰峰值 (rad/s) |
|---:|---:|---:|---:|---:|---:|---:|
| 0.01 | 0 | 0 | 0.310 | 0.00 | 0.000 | 0.0 |
| 0.02 | 0 | 0 | 0.381 | 0.48 | 0.011 | 0.9 |
| 0.025 | 0 | 0 | n/a | 0.84 | 6.480 | 14.0 |
| 0.05 | 0 | 0 | n/a | 9.18 | 19.424 | 69.2 |
| 0.1 | 0 | 0 | n/a | 15.21 | 40.000 | 124.7 |
| 0.01 | 1 | 10 | 0.331 | 0.00 | 0.000 | 0.0 |
| 0.02 | 1 | 20 | n/a | 4.75 | 9.821 | 31.4 |
| 0.025 | 1 | 25 | n/a | 10.32 | 11.800 | 51.7 |
| 0.05 | 1 | 50 | n/a | 26.37 | 29.948 | 131.1 |
| 0.1 | 1 | 100 | n/a | 50.06 | 37.511 | 223.3 |

`n/a` = 在 8 s 记录结束前没有进入并保持在 ±2% 带；`尾窗峰峰值` = 完整记录最后 10%（0.8 s）的 max−min。完整指标（含峰值/最低转速、饱和时长）见 [`results/sampling_delay_metrics.csv`](results/sampling_delay_metrics.csv)，逐拍轨迹（10 列，含每次控制实际读取的 `measurement_rad_s`）见 [`results/sampling_delay_traces.csv`](results/sampling_delay_traces.csv)。

- **一拍延迟不必然失稳，要看实际延迟时间**：`Ts=0.01 s` 加一拍（10 ms）后仍然无超调，调节时间 0.310 → 0.331 s（约 +6.6%），尾窗峰峰值 0；但 `Ts=0.02 s` 无延迟还能 0.381 s 稳定（超调 0.48%、尾窗 0.9 rad/s），一拍 **20 ms** 延迟就持续振荡：尾窗 92.78–124.19 rad/s（峰峰值 31.4，约为给定的 26%）、稳态误差 9.82 rad/s（8.18%），8 s 内无法稳定。
- **“一拍”和 Ts 必须一起报告**：同样一拍，10 ms 可稳、20 ms（`Ts=0.02`）不行；无延迟时 `Ts=0.025 s` 已不收敛，而 0.02 s 可以。本网格没有在同一 Ts 下扫描多拍延迟，不能据此给出普适的“20 ms 临界延迟”或“Ts 必须小于 0.02 s”；结论只适用于这组增益、对象、±12 V/AW 与 8 s 条件。
- **仅看超调会漏判**：`Ts=0.025 s, d=0` 的超调只有 0.84%（<1%），但尾窗峰峰值 14.0 rad/s、稳态误差 6.48 rad/s，调节时间 `n/a`。仅看均值型稳态误差也会误判：`Ts=0.1 s` 一拍延迟的稳态误差 37.51 小于无延迟的 40.00，但尾窗峰峰值从 124.7 增大到 223.3（尾窗约 −57.8 到 165.5 rad/s）。因此要同时看调节时间、尾窗峰峰值与稳态误差。
- **调节时间口径修复（Issue #9）**：旧 `settling_time` 只要求末尾最后一个样本在带内，会把持续振荡末端的单个带内样本误报为调节时间（`Ts=0.02 s, d=1` 误报 7.992 s；`Ts=0.05 s, d=1` 误报 7.998 s）。v0.5.0 起要求最后一个带外样本之后至少有 2 个连续带内样本，否则为 `n/a`；`min_inside_samples=1` 仅保留作旧口径复现。W4 的正式结果重新生成后逐字节不变。
- 完整条件、机制解释、指标口径、图读法与局限见 [docs/digital.md](docs/digital.md)；数据/图由 `python -m dc_motor_lab sampling-delay` 重新生成。GitHub Actions 仍未配置/验证（当前 `gh` token 缺 `workflow` scope，Issue #8 保持打开）；W6 的参数摄动见下一节。

### 已完成：K/τ 参数摄动与固定增益鲁棒性边界（W6）

条件：`r = 120 rad/s`、`Ts = 0.01 s`、无测量延迟、空载、`ω[0] = 0`、8 s；`Kp = 1`、`Ki = 5`、`Kd = 0.002`、`±12 V` 限幅、anti-windup 开启。**所有案例固定同一组增益，没有针对 K 或 τ 重调**。对象增益取 `K = 8, 10, 12, 16, 20, 24, 28, 32, 40 (rad/s)/V`（9 个），时间常数取 `τ = 0.125, 0.2, 0.25, 0.375, 0.5 s`（5 个），共 **45 个全因子案例**；没有删掉失败点。`K = 8` 的空载稳态需要 `r/K = 15 V > 12 V`，`K = 10` 恰好需要 12 V，其余 K 的稳态所需电压低于 12 V。`n/a` = 8 s 内没有满足 ±2% 双样本调节时间口径（不等于发散）。

![K/τ 参数摄动：四格边界热图](results/parameter_sweep.png)

![固定增益下五个代表案例的启动与尾窗逐拍轨迹](results/parameter_sweep_traces.png)

`parameter_sweep.png` 是 2×2 热图（调节时间、超调、尾窗 p-p、稳态误差），灰格为调节时间 `n/a`，黑框标出标称 `K = 20, τ = 0.25`；`parameter_sweep_traces.png` 每行一个案例：左列 0–2 s 启动，右列 **7.8–8.0 s 尾窗，逐拍 marker、自动缩放 y 轴**（否则 110↔120 的 10 rad/s 摆幅在 0–150 量程里很难看清）。

| τ (s) \ K | 8 | 10 | 12 | 16 | 20 | 24 | 28 | 32 | 40 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.5 | n/a | 稳 | 稳 | 稳 | 稳 | 稳 | 稳 | 稳 | 稳 |
| 0.375 | n/a | 稳 | 稳 | 稳 | 稳 | 稳 | 稳 | 稳 | 稳 |
| 0.25 | n/a | 稳 | 稳 | 稳 | 稳 | 稳 | 稳 | 稳 | n/a |
| 0.2 | n/a | 稳 | 稳 | 稳 | 稳 | 稳 | 稳 | n/a | n/a |
| 0.125 | n/a | 稳 | 稳 | 稳 | n/a | n/a | n/a | n/a | n/a |

`稳` = `settling_time_s` 不是 `None`；**32 个稳 / 13 个 `n/a`**。13 个 `n/a` 中，5 个是 `K = 8`（所有 τ）的电压不可达，8 个是振荡未稳（τ = 0.125 的 K = 20–40；τ = 0.2 的 K = 32、40；τ = 0.25 的 K = 40）。

| 案例 | 上升 (s) | 超调 (%) | 调节 (s) | SSE (rad/s) | 尾窗 p-p (rad/s) | 峰值 (rad/s) | 饱和 (s) | 读法 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| K=20, τ=0.25 | 0.137 | 0.000 | 0.310 | 0.000 | 0.000 | 120.000 | 0.15 | 标称；与 W5 的 Ts=0.01、d=0 基线一致 |
| K=8, τ=0.25 | n/a | 0.000 | n/a | 24.000 | 0.000 | 96.000 | 8.00 | 电压不可达：平在 96，不是振荡 |
| K=10, τ=0.25 | 0.549 | 0.000 | 1.072 | 0.000 | 0.000 | 120.000 | 0.58 | 恰好 12 V；可达但明显更慢、零稳态裕量 |
| K=20, τ=0.125 | 0.068 | 0.936 | n/a | 4.936 | 9.994 | 121.123 | 4.01 | 超调 <1%，但 2 拍振荡（110.006↔120） |
| K=40, τ=0.25 | 0.057 | 4.090 | n/a | 7.437 | 14.692 | 124.907 | 4.01 | 高 K；2 拍振荡（105.308↔120） |
| K=40, τ=0.125 | 0.029 | 18.159 | n/a | 6.440 | 55.810 | 141.791 | 4.99 | 最严重；多拍摆动，不是简单两值交替 |
| K=40, τ=0.5 | 0.115 | 0.000 | 0.164 | 0.000 | 0.000 | 120.000 | 0.13 | 高 K 在较大 τ 下能稳且无超调 |
| K=28, τ=0.2 | 0.070 | 0.237 | 0.201 | 0.000 | 0.047 | 120.284 | 0.08 | 边界内侧：小超调、小残差，仍判稳 |

- **低 K 与高 K 的失败不是同一种**：`K = 8` 的 `tail_pp ≈ 0` 是因为转速停在 96（`K·12 V`），SSE ≈24 rad/s（20%）；它最平稳，却完全不可接受。`K = 10` 五个 τ 都能稳、无超调，但 τ=0.25 的调节时间 1.072 s 是标称的 3.45 倍，稳态电压占满 12 V、没有余量。**不能用同一句“n/a 就是不稳”概括它们**。
- **高 K / 小 τ 的边界是交互的**：`K=40` 在 τ=0.25 失败，在 τ=0.375 / 0.5 却能稳且无超调；`K=32, τ=0.2` 失败，`K=28, τ=0.2` 仍稳。没有“K 超过某个值必然发散”的单参数阈值；`K=20, τ=0.125` 超调只有 0.94% 却 `n/a`，说明超调量也不是合格判据。
- **2 拍周期与抽样别名**：`K=20, τ=0.125` 的尾窗在 120.000 与 110.006 rad/s 间逐拍交替（周期 0.02 s），但每 0.1 s 抽样看到的**全是约 120.000**；`K=40, τ=0.25` 的 105.308↔120 若每 0.1 s 抽样则全是 105.308，像“平稳地偏低”。必须看完整 0.01 s 记录（`parameter_sweep_traces.csv` 每案 801 行）和逐拍 marker。`K=40, τ=0.125` 的末 10 个样本有多个不同电平，不能把全部失败都说成 2 拍交替。
- **探索性关 D / 关 AW（不进入正式 45 案例，也不是调参建议）**：`--kd 0` 后 `K=20, τ=0.125`（0.256 s）与 `K=40, τ=0.25`（0.107 s）都稳定，但最严重的 `K=40, τ=0.125` 仍 `n/a`、超调 14.31%、尾窗 p-p 53.90 rad/s；标称还从 0.310 s 变慢到 0.336 s。关 AW（D 仍开）时三个案例的振荡仍在，但均值回到接近 120、SSE 从 4.94/7.44/6.44 降到约 0.06/0.09/0.12 rad/s——**SSE 小并不等于稳定，AW 改变的是振荡的中心/不对称性**。
- **结论边界**：固定增益、一阶理想模型、无噪声/量化/执行器延迟/负载、8 s 有限窗、45 个网格点；没有解析稳定性证明，2 拍周期只是离散轨迹的观察，不称“严格极限环”或“线性不稳定”。完整 45 行表、机制、探索性对照、复现选项与局限见 [docs/robustness.md](docs/robustness.md)；原始数据见 [`results/parameter_sweep_metrics.csv`](results/parameter_sweep_metrics.csv)（25 列 × 45 行）与 [`results/parameter_sweep_traces.csv`](results/parameter_sweep_traces.csv)（9 列 × 36,045 行）。

## 范围与非目标

### v1.0 计划做

- [x] 一阶直流电机模型：参数文档、精确 ZOH 离散、开环阶跃验证（终值、63.2% 时刻）与图/CSV。
- [x] 离散 PID：P / PI / PID 对比；微分作用放在测量值上，避免给定突变时产生微分冲击。
- [x] 电压限幅，以及开启 / 关闭抗积分饱和（anti-windup）的对比。
- [x] 负载转矩扰动实验与恢复性能评价。
- [x] 自动计算上升时间、超调量、调节时间、稳态误差、扰动恢复时间，并用测试验证算法。
- [x] 至少 5 组可复现图或表：开环阶跃、P/PI/PID 对比（含默认 PID 轨迹）、限幅与 anti-windup 前后、负载扰动、采样周期与一拍测量延迟（W5）、K/τ 参数摄动（W6，2 张图；共 6 组）。
- [x] `pytest` 自动化测试：本地 179 项全部通过（W6 后；其中 25 项为 W6 新增，154 项为 W5 后）。
- [ ] GitHub Actions CI：当前 `gh` token 缺 `workflow` scope，远端 CI 尚未配置/验证，不能声称 CI 绿灯。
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
- 限幅/anti-windup 对照命令 `python -m dc_motor_lab anti-windup` 与负载扰动命令 `python -m dc_motor_lab load-disturbance`，以及 `results/saturation_antiwindup.png/.csv`、`results/load_disturbance.png`、`results/load_disturbance_metrics.csv`、`results/load_disturbance_traces.csv`。
- W5 采样周期/测量延迟命令 `python -m dc_motor_lab sampling-delay`，以及 `results/sampling_delay.png`、`results/sampling_delay_metrics.csv`、`results/sampling_delay_traces.csv`；`measurement_delay_steps` 支持与尾窗峰峰值诊断。
- W6 参数摄动命令 `python -m dc_motor_lab parameter-sweep`，以及 `results/parameter_sweep.png`、`results/parameter_sweep_traces.png`、`results/parameter_sweep_metrics.csv`、`results/parameter_sweep_traces.csv`；45 点 K/τ 网格、固定增益边界矩阵与 2 拍振荡/抽样别名诊断。
- 模型推导、假设与参数来源：[docs/model.md](docs/model.md)。
- 控制实现、指标定义、整定依据与 P/PI/PID 结果讨论：[docs/controller.md](docs/controller.md)。
- 工程约束实验（限幅/AW 对照、负载扰动恢复）、机制解释、复现与局限：[docs/engineering.md](docs/engineering.md)。
- 数字实现实验（采样周期与一拍测量延迟）、尾窗峰峰值、调节时间口径修订、指标/轨迹 CSV 与机制解释：[docs/digital.md](docs/digital.md)。
- 参数摄动实验（K/τ 固定增益鲁棒性）、2 拍振荡与抽样别名、D/AW 探索性诊断、45 行完整指标表与图读法：[docs/robustness.md](docs/robustness.md)。
- 179 项 pytest 测试，覆盖模型、开环/闭环实验、控制器、指标、CSV、W4 限幅/负载实验、W5 采样/延迟、W6 参数摄动与 CLI；本地全部通过。
- 第 1 周的建模 Issue `#1`、范围文档 Issue `#2`，W2/W3 的闭环 Issue `#4`，W4 的限幅/负载 Issue `#6`，W5 的采样/延迟与 CI Issue `#8`、指标修复 Issue `#9`，以及 W6 的参数摄动 Issue `#11`。Issue `#8` 仍打开（CI 待授权），`#11` 随 W6 完成关闭。

**还没有**：测量噪声/编码器量化、GitHub Actions（仍被 `workflow` scope 阻塞）、`docs/report.md` 和 `v1.0.0` Release。上面“计划做”中未勾选的条目都还没有完成。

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

重跑限幅/anti-windup 对照（`results/saturation_antiwindup.png` 与 `saturation_antiwindup_metrics.csv`）：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab anti-windup
```

重跑负载扰动实验（`results/load_disturbance.png`、`load_disturbance_metrics.csv` 与 `load_disturbance_traces.csv`）：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab load-disturbance
```

重跑 W5 采样周期/测量延迟实验（`results/sampling_delay.png`、`sampling_delay_metrics.csv` 与 `sampling_delay_traces.csv`）：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab sampling-delay
```

`sampling-delay` 支持 `--periods`、`--delay-steps`、`--duration`、`--kp`、`--ki`、`--kd`、`--setpoint`、`--output-dir`；`--duration` 必须是所有 `--periods` 的整数倍，否则退出码 2 并说明哪个 Ts 不满足。完整选项与限制见 [docs/digital.md](docs/digital.md)。

重跑 W6 参数摄动实验（`results/parameter_sweep.png`、`parameter_sweep_traces.png`、`parameter_sweep_metrics.csv` 与 `parameter_sweep_traces.csv`）：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab parameter-sweep
```

`parameter-sweep` 支持 `--kp`、`--ki`、`--kd`、`--k-values`、`--tau-values`、`--ts`、`--duration`、`--setpoint`、`--output-dir`；`--k-values` / `--tau-values` 是逗号分隔的有限正数、不能重复，`--duration` 必须是 `--ts` 的整数倍，非法输入退出码 2 且不写文件、不创建输出目录。默认生成 45 个案例、36,045 行逐拍轨迹；若要重做探索性“关 D”对照，请使用单独的 `--output-dir`：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab parameter-sweep --k-values 20,40 --tau-values 0.125,0.25 --kd 0 --output-dir results\w6_kd0
```

完整选项、图读法、探索性 AW 对照与限制见 [docs/robustness.md](docs/robustness.md)。

运行全部测试：

```powershell
.\.venv\Scripts\python.exe -m pytest -q
```

版本输出应为：

```text
dc-motor-control-lab 0.9.0
```

## 说明

- 本项目是个人自学仿真项目，不含硬件实测。
- 电机参数明确标为教学用标称参数，不冒充实测数据；来源和假设见 [docs/model.md](docs/model.md)。
- 离散 PID、指标定义、整定依据与局限见 [docs/controller.md](docs/controller.md)。
- 限幅/anti-windup 与负载扰动实验的条件、机制解释与局限见 [docs/engineering.md](docs/engineering.md)。
- 采样周期/一拍测量延迟、尾窗峰峰值与调节时间口径修订见 [docs/digital.md](docs/digital.md)。
- K/τ 参数摄动、固定增益鲁棒性边界、2 拍振荡与抽样别名见 [docs/robustness.md](docs/robustness.md)。
- 后续实验结果会由仓库中的脚本生成，不手工编造数值。
