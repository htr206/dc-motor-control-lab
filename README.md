# 直流电机闭环调速实验台

用 Python 把自动控制原理中的建模、PID 和时域指标，做成一个可运行、可复现、能讲清楚的实验项目。

> **当前版本：v1.0.0-rc.1 预发布候选版（2026-12-29，PEP 440 `1.0.0rc1`）** · [Release Notes](https://github.com/htr206/dc-motor-control-lab/releases/tag/v1.0.0-rc.1) · [完整作品报告](docs/report.md) · [MIT LICENSE](LICENSE)
>
> **已完成 W1–W7**：一阶模型与精确 ZOH 离散、开环阶跃、离散 PID 与 P/PI/PID 对比、自动时域指标、电压限幅/anti-windup 对照、负载扰动、采样周期/一拍延迟、K/τ 参数摄动（W6）、测量噪声/编码器量化与 D 噪声敏感性（W7，24 个 case）。**269 项本地 pytest 测试通过**；一条 `reproduce` 命令可重新生成全部 **23 个结果文件**并写出 `SHA256SUMS.txt`，`reproduce --verify` 先核对现有结果、再在临时目录重跑比对。历史里程碑 [`v0.1.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.1.0)、[`v0.2.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.2.0)、[`v0.4.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.4.0)、[`v0.5.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.5.0)、[`v0.9.0`](https://github.com/htr206/dc-motor-control-lab/releases/tag/v0.9.0) 均已发布。
>
> **W8 收尾中（2026-12-30 更新）**：已在全新目录/全新 venv 完成 Windows + Python 3.13 的两轮干净 clone 验收（`269 passed`、`reproduce --verify` PASSED），并修复了跨平台 CSV 行尾问题（见 [docs/acceptance.md](docs/acceptance.md)）；3 分钟讲解稿与 10 个追问已准备（[docs/talk-3min.md](docs/talk-3min.md)，待本人不看稿复述）。GitHub Actions CI 仍因缺 `workflow` scope 未运行（workflow 已在本地分支 `ci/github-actions-v3` 备好，待授权推送；Issue #8 打开）；正式 `v1.0.0` 尚未发布，最新 Release 仍是预发布 `v1.0.0-rc.1`。本仓库不声称 CI 通过。

## 3 分钟看懂这个项目

**问题**：电枢电压被限制在 ±12 V、还有负载扰动时，怎样用离散 PID 让直流电机转速较快、平稳地跟踪阶跃给定？PID 的每一项到底带来了什么代价？

**方法**：一阶直流电机模型（`K = 20`、`τ = 0.25 s`，教学用标称参数）+ 精确 ZOH 离散 + 位置式离散 PID（微分作用在测量值上，带输出限幅与条件积分 anti-windup）。所有实验固定参数、明确种子、保留失败点，结果由脚本生成而不是手工填写。

**证据**：8 个实验族、23 个结果文件、6 组以上图/表；一条 `reproduce` 可全部重跑，`reproduce --verify` 用 SHA-256 检查结果；269 项本地测试。完整叙述见 [docs/report.md](docs/report.md)，逐周细节见 `docs/` 的专题文档。

**五条最值得记住的结果**：

1. **积分不可少，D 的收益有限**：P 因结构原因有 5.714 rad/s（4.76%）稳态误差；PI/PID 把 SSE 降到 0。但无噪声标称下 PID 的调节时间 0.310 s 只比 PI 的 0.336 s 快约 7.6%，不能把 PID 说成全面胜出。
2. **限幅先改变动态，anti-windup 再修正积分**：无限幅参考首拍需要 126 V（只是理想对照）。同样 ±12 V 下，关 AW 超调 27.64%、0.798 s 才进带；开 AW 超调 0%、0.310 s。但 AW 不能消除限幅代价：无限幅参考的 0.030 s 仍远快于 0.310 s。
3. **“n/a”不等于“发散”，一个指标会漏判**：`Ts = 0.025 s` 无延迟时超调只有 0.84%，却已持续振荡（尾窗 p-p 14.0 rad/s、调节 `n/a`）；`Ts = 0.01 s` 加一拍 10 ms 延迟仍可稳（0.331 s），而 `Ts = 0.02 s` 加一拍 20 ms 延迟 8 s 内无法稳定。必须同时看调节时间、尾窗峰峰值与 SSE。
4. **固定增益的鲁棒边界是 K 与 τ 的交互**：45 个 K/τ 点中 32 个判稳、13 个 `n/a`。`K = 8` 是 12 V 下转速只能到 96 rad/s 的**电压不可达**，尾窗很平稳却 SSE = 24 rad/s；高 K/小 τ（如 `K = 40, τ = 0.125`）则是多拍离散振荡。`K = 20, τ = 0.125` 的 2 拍交替若每 0.1 s 抽样会全部看起来“约 120”，说明必须看完整 0.01 s 记录。
5. **测量不干净时，D 会放大高频抖动，调节时间也变得脆弱**：σ = 0.25–1 rad/s 时 PID 的尾窗转速 std 约比 PI 高 20%、Δu RMS 约高 53%。σ = 1 时两者都 30/30 判稳，但调节时间均值从约 0.34/0.31 s 跳到 5.621/7.009 s——这是“最后一次离开 ±2% 带”的指标被随机尖峰主导，**不是出现了新的慢模态**。128 counts 的 PID 调节时间 7.971 s、64 counts 两者 `n/a` 是单次确定性结果，不能当统计平均，也不能称为严格极限环。

**局限（先看这里）**：全部是数值仿真，不是硬件实测；参数是教学用标称值；W4–W7 固定同一组增益，没有重新整定；记录 8 s（W4 部分 4/5 s）；W7 噪声只有 30 个固定种子、量化只有单次运行；没有 D 滤波/观测器。**CI 未运行、正式 v1.0.0 未发布；干净 clone 验收已完成（Windows + Python 3.13，见 [docs/acceptance.md](docs/acceptance.md)）**——详见 [docs/report.md](docs/report.md) 第 7、9 节。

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

### 已完成：测量噪声、编码器量化与 D 的噪声敏感性（W7）

条件：`r = 120 rad/s`、`Ts = 0.01 s`、8 s、`±12 V`、anti-windup 开、无测量延迟、空载；PI/PID 固定 `Kp = 1`、`Ki = 5`，仅 PID `Kd = 0.002` 非零，**不针对传感器条件重新整定**。控制器读到的 `measurement` 才带噪声/量化，真实 `speed` 不直接加噪；噪声先加、量化后做。正式网格共 **24 个 case**：12 个噪声（6 档 σ × 2 控制器 × 30 个固定种子配对重复）+ 12 个量化（6 档 counts × 2 控制器 × 单次确定性运行）。

![测量噪声与编码器量化的尾窗抖动汇总](results/noise_quantization.png)

![σ=1 与 128 counts/rev 的代表轨迹尾窗对比](results/noise_quantization_traces.png)

**测量噪声**（σ 单位 rad/s；30 个种子 `20261229–20261258`；同一 σ 下 PI/PID 共用同一串噪声；尾窗 = 最后 10%）

| σ | 尾窗真实转速 std PI/PID (rad/s) | 尾窗转速 p-p PI/PID (rad/s) | Δu RMS PI/PID (V) | 成功判稳 PI/PID | 成功样本调节均值 PI/PID (s) |
|---:|---:|---:|---:|---:|---:|
| 0 | 0.000 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 | 30/30 / 30/30 | 0.336 / 0.310 |
| 0.25 | 0.199 / 0.238 | 0.974 / 1.145 | 0.534 / 0.816 | 30/30 / 30/30 | 0.338 / 0.323 |
| 0.5 | 0.399 / 0.477 | 1.948 / 2.290 | 1.068 / 1.633 | 30/30 / 30/30 | 0.360 / 0.358 |
| 1 | 0.798 / 0.954 | 3.895 / 4.568 | 2.137 / 3.263 | 30/30 / 30/30 | 5.621 / 7.009 |
| 2 | 1.591 / 1.847 | 7.777 / 8.827 | 4.245 / 6.171 | 24/30 / 20/30 | 7.928 / 7.958 |
| 4 | 2.938 / 3.217 | 14.116 / 15.109 | 7.426 / 9.377 | 10/30 / 6/30 | 7.980 / 7.977 |

**编码器量化**（无噪声、单次确定性运行；`Δω = 2π/(counts·Ts)`；没有重复，不能当统计平均）

| counts/rev | Δω (rad/s) | 调节 PI/PID (s) | 尾窗转速 p-p PI/PID (rad/s) | 尾窗真实转速 std PI/PID (rad/s) | Δu RMS PI/PID (V) | 成功 PI/PID |
|---:|---:|---:|---:|---:|---:|---:|
| 4096 | 0.153 | 0.336 / 0.307 | 0.125 / 0.149 | 0.036 / 0.045 | 0.117 / 0.153 | 1/1 / 1/1 |
| 1024 | 0.614 | 0.333 / 0.330 | 0.498 / 0.595 | 0.146 / 0.189 | 0.584 / 0.795 | 1/1 / 1/1 |
| 512 | 1.227 | 0.337 / 0.327 | 0.995 / 1.188 | 0.292 / 0.356 | 0.825 / 1.074 | 1/1 / 1/1 |
| 256 | 2.454 | 0.317 / 0.441 | 1.977 / 2.375 | 0.572 / 0.634 | 1.132 / 1.474 | 1/1 / 1/1 |
| 128 | 4.909 | 0.474 / 7.971 | 3.969 / 4.737 | 1.169 / 1.508 | 4.736 / 6.480 | 1/1 / 1/1 |
| 64 | 9.817 | n/a / n/a | 8.007 / 9.547 | 2.330 / 2.823 | 6.702 / 8.842 | 0/1 / 0/1 |

- **D 的噪声代价在很小噪声下就出现**：σ = 0.25–1 的三档里，PID 相对 PI 的尾窗真实转速 std 约高 19.6%、尾窗转速 p-p 约高 17–18%、尾窗施加电压 std 约高 42%、Δu RMS 约高 53%（σ = 1：2.137 → 3.263 V）。σ = 2/4 时倍率收窄（Δu RMS +45%/+26%），但 PID 的抖动仍高于 PI，成功判稳次数也更少（σ = 2：20/30 vs 24/30；σ = 4：6/30 vs 10/30）。
- **σ = 1 的调节时间“暴涨”是指标现象，不是新慢模态**：PI/PID 都是 30/30 判稳，但成功样本的调节时间均值从约 0.34/0.31 s 变为 5.621/7.009 s。±2% 带半宽只有 2.4 rad/s，而 σ = 1 的尾窗转速 p-p 已达 3.90/4.57 rad/s；随机尖峰反复把真实转速推出带外，最后一次回来落在记录后段。不能把 5.6/7.0 s 解释为系统真的慢了 5–7 s；必须同时看成功率、尾窗分布与逐重复数据。
- **量化越粗，抖动越大；D 放大量化台阶**：counts 从 4096 降到 64，PI 尾窗速度 p-p 从 0.125 增至 8.007 rad/s，PID 从 0.149 增至 9.547 rad/s；Δu RMS 从 PI 0.117 增至 6.702 V，PID 0.153 增至 8.842 V。所有 counts 档下，PID 的尾窗 p-p 约高 19–20%、Δu RMS 约高 30–37%。4096 counts 时几乎回到无噪声表现（0.336 / 0.307 s）。
- **128/64 counts 单独读**：128 counts 的 PI 调节 0.474 s，PID 为 7.971 s（接近记录末端才最后一次满足进带条件），尾窗 p-p 3.969/4.737 rad/s、Δu RMS 4.736/6.480 V；64 counts 两者 `n_settled = 0/1`、调节 `n/a`，但尾窗 p-p 仍有 8.007/9.547 rad/s。它们是单条确定性轨迹，不是统计平均；`n/a` 只表示这 8 s 内没满足“最后一次进带并保持”的条件，不等于发散，也不能称为“严格极限环”。
- **综合**：在本对象、固定增益与 8 s 条件下，D 的调节时间收益（无噪声约 7.6%）不足以抵消它在测量不干净时带来的尾窗转速/电压抖动与执行器逐拍变化；PI 是更稳健的默认选择。**这不是“PI 全面更优”**——换对象、重新整定、带滤波的 D 或观测器都可能改变权衡，均未在本实验验证。
- 完整 24 行指标表、传感器模型、指标定义、方法学发现与局限见 [docs/sensor.md](docs/sensor.md)；数据见 `results/noise_quantization_metrics.csv`（24 行）、`results/noise_quantization_replicates.csv`（372 行）、`results/noise_quantization_traces.csv`（19,224 行）；命令为 `python -m dc_motor_lab noise-quantization`。

## 范围与非目标

### v1.0 计划做（W8 收尾中）

- [x] 一阶直流电机模型：参数文档、精确 ZOH 离散、开环阶跃验证（终值、63.2% 时刻）与图/CSV。
- [x] 离散 PID：P / PI / PID 对比；微分作用放在测量值上，避免给定突变时产生微分冲击。
- [x] 电压限幅，以及开启 / 关闭抗积分饱和（anti-windup）的对比。
- [x] 负载转矩扰动实验与恢复性能评价。
- [x] 自动计算上升时间、超调量、调节时间、稳态误差、扰动恢复时间，并用测试验证算法。
- [x] 至少 5 组可复现图或表：开环阶跃、P/PI/PID 对比（含默认 PID 轨迹）、限幅与 anti-windup 前后、负载扰动、采样周期与一拍测量延迟（W5）、K/τ 参数摄动（W6，2 张图；共 6 组）。
- [x] W7 测量噪声/编码器量化与 D 噪声敏感性实验：24 个 case、3 个 CSV（24 / 372 / 19,224 行）与 2 张图；模型默认关闭，W2–W6 行为与旧 18 个结果文件逐字节不变（W7 新增 5 个结果）。
- [x] 一条命令复现与校验：`reproduce` 重跑 8 个实验、生成 23 个结果与 `results/SHA256SUMS.txt`；`reproduce --verify` 先核对现有结果、再在临时目录重跑比对，失败时不改写结果或清单。
- [x] `pytest` 自动化测试：本地 **269 项**全部通过（W6 后 179 项；W7 新增 90 项：传感器/实验 69、复现/哈希 14、CLI/篡改 7）。
- [x] 作品化文档与发布准备：README 摘要与 W7 结果、`docs/report.md`、`docs/sensor.md`、MIT `LICENSE`、Release Notes、`v1.0.0-rc.1` 预发布。
- [x] 干净 clone/新环境验收（Windows + Python 3.13 全新目录/venv，269 passed、verify PASSED；发现并修复 CSV 行尾的跨平台校验问题；见 [docs/acceptance.md](docs/acceptance.md)）。
- [x] 3 分钟讲解提纲与 10 个追问（[docs/talk-3min.md](docs/talk-3min.md)；本人不看稿复述/录音的复盘记录仍待完成）。
- [ ] GitHub Actions CI：workflow 已在本地 `ci/github-actions-v3` 备好（Windows + Python 3.13：`pytest -q`、`reproduce --verify`、`git diff --exit-code`），但当前授权缺 `workflow` scope、尚未推送，远端 CI 未配置/未验证；不能声称 CI 绿灯或添加徽章。
- [ ] 正式 `v1.0.0` Release：需等 CI 绿灯、最终验收与讲解复盘后发布。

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
>
> **W8 收尾中（2026-12-29）**：第 1 项干净 clone/新环境验收已在 Windows + Python 3.13 完成（[docs/acceptance.md](docs/acceptance.md)）；第 2–5 项与第 7 项已有证据；第 6 项 CI 仍缺 `workflow` scope（Issue #8 打开），第 8 项讲解稿已准备但本人复述复盘未完成。因此当前发布的是预发布 **`v1.0.0-rc.1`**，不是正式 `v1.0.0`。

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
- W7 噪声/量化命令 `python -m dc_motor_lab noise-quantization`，以及 `results/noise_quantization.png`、`results/noise_quantization_traces.png`、`results/noise_quantization_metrics.csv`（24 行）、`results/noise_quantization_replicates.csv`（372 行）、`results/noise_quantization_traces.csv`（19,224 行）；可选 `--noise-stds`、`--encoder-counts`、`--replicates`、`--seed`、`--output-dir`。
- 一条命令全量复现与校验 `python -m dc_motor_lab reproduce` / `reproduce --verify`，以及 `results/SHA256SUMS.txt`（23 个结果文件的 SHA-256 清单）；完整实现在 `src/dc_motor_lab/reproducibility.py`。
- 模型推导、假设与参数来源：[docs/model.md](docs/model.md)。
- 控制实现、指标定义、整定依据与 P/PI/PID 结果讨论：[docs/controller.md](docs/controller.md)。
- 工程约束实验（限幅/AW 对照、负载扰动恢复）、机制解释、复现与局限：[docs/engineering.md](docs/engineering.md)。
- 数字实现实验（采样周期与一拍测量延迟）、尾窗峰峰值、调节时间口径修订、指标/轨迹 CSV 与机制解释：[docs/digital.md](docs/digital.md)。
- 参数摄动实验（K/τ 固定增益鲁棒性）、2 拍振荡与抽样别名、D/AW 探索性诊断、45 行完整指标表与图读法：[docs/robustness.md](docs/robustness.md)。
- 噪声/量化实验的条件、传感器模型、24 行完整指标表、调节时间脆弱性与方法学局限：[docs/sensor.md](docs/sensor.md)。
- 完整作品报告（问题—模型—指标—W1–W7 结果—局限—复现—W8 计划）：[docs/report.md](docs/report.md)；许可：[LICENSE](LICENSE)（MIT）。
- 干净 clone/新环境验收记录、发现的问题与修复：[docs/acceptance.md](docs/acceptance.md)；3 分钟讲解稿与 10 个追问：[docs/talk-3min.md](docs/talk-3min.md)。
- 269 项 pytest 测试，覆盖模型、开环/闭环实验、控制器、指标、CSV、W4 限幅/负载实验、W5 采样/延迟、W6 参数摄动、W7 传感器模型/统计/量化实验、复现清单/哈希/CLI 与 `--verify` 篡改检测；本地全部通过。
- 第 1 周的建模 Issue `#1`、范围文档 Issue `#2`，W2/W3 的闭环 Issue `#4`，W4 的限幅/负载 Issue `#6`，W5 的采样/延迟与 CI Issue `#8`、指标修复 Issue `#9`，W6 的参数摄动 Issue `#11`，以及 W7 的作品化 Issue `#13`。Issue `#13` 随 W7 PR 关闭；Issue `#8` 仍打开（CI 待授权）；`#11` 随 W6 完成关闭。

**还没有**：GitHub Actions CI（仍被 `workflow` scope 阻塞，Issue `#8`；**未运行，不声称通过**）、正式 `v1.0.0` Release、本人不看稿复述后的讲解复盘记录。干净 clone/新环境验收已在 Windows + Python 3.13 完成，讲解稿已写；上面“计划做”中未勾选的条目都还没有完成。

## 技术栈

Python 3.13 · NumPy · Matplotlib · pytest · Git / GitHub

## 本地运行

以下命令在项目根目录的 PowerShell 中执行。当前开发环境为 Windows + Python 3.13 + NumPy + Matplotlib + pytest，依赖声明在 `pyproject.toml`。若还没有虚拟环境，先准备：

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
```

如果默认 PyPI 源下载很慢，可用清华镜像安装（本次干净验收即如此绕过默认源卡住；镜像只影响下载通道，不改变依赖约束）：

```powershell
.\.venv\Scripts\python.exe -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple -e ".[dev]"
```

> 上述安装步骤已在全新目录 + 全新 `.venv` 中实际走通（Windows、Python 3.13.11、`numpy 2.6.0`、`matplotlib 3.11.2`、`pytest 9.2.0`）；完整记录与已知边界见 [docs/acceptance.md](docs/acceptance.md)。

查看版本（也是不带参数时的默认输出）：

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

重跑 W7 噪声/量化实验（`results/noise_quantization.png`、`noise_quantization_traces.png`、`noise_quantization_metrics.csv`、`noise_quantization_replicates.csv`、`noise_quantization_traces.csv`）：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab noise-quantization
```

`noise-quantization` 默认生成 24 个 case 与 5 个文件；支持 `--noise-stds`、`--encoder-counts`、`--replicates`、`--seed`、`--output-dir`。`--noise-stds` / `--encoder-counts` 是逗号分隔且不能重复的数值（噪声为非负有限数、counts 为 ≥2 的整数），`--replicates` 为正整数、`--seed` 为非负整数；非法输入退出码 2，且不写文件、不创建输出目录。自定义网格请使用单独目录，以免覆盖正式结果：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab noise-quantization `
  --noise-stds 0,1 --encoder-counts 1024 --replicates 2 --seed 7 `
  --output-dir D:\AutomationLab\cache\w7_custom
```

完整定义、24 行表与图读法见 [docs/sensor.md](docs/sensor.md)。

### 一条命令复现全部结果与校验（W7）

```powershell
# 重跑全部 8 个实验 → 23 个结果文件 + results/SHA256SUMS.txt
.\.venv\Scripts\python.exe -m dc_motor_lab reproduce

# 先核对已有结果与清单，再在系统临时目录从零重跑并逐文件比对
.\.venv\Scripts\python.exe -m dc_motor_lab reproduce --verify
```

- `reproduce` 默认写入 `results/`；期望顶层结果名恰好为 23 个（旧 18 个 + W7 的 2 张图 + 3 个 CSV）。缺文件或多出顶层 CSV/PNG 时返回 1，且不写清单；正常结束时写出 `results/SHA256SUMS.txt`（每行 `<sha256>  <filename>`，共 23 行）。成功输出末行类似 `Checksum manifest: results\SHA256SUMS.txt (23 files, SHA-256; verify with ...)`。
- `reproduce --verify` **不先重跑**：它先检查清单存在且恰好列出预期 23 个结果，再重新计算**现有**结果文件的 SHA-256。若有 `changed:` / `missing:` / `unexpected:`，返回 1 并明确提示“没有重跑、没有覆盖或添加”，原结果与清单保持不变。现有结果全部一致后，才在临时目录从零重跑 8 个实验并再次比对；不一致返回 1，原结果与清单仍保持不变；一致打印 `Checksum verification PASSED: all 23 result files ... both before and after a fresh rerun (SHA-256).` 并返回 0。缺清单/清单名单不对返回 2。通过时也不会改写文件。
- 已验证的篡改场景（并已纳入 `tests/test_cli.py`）：改动一个结果（如 `open_loop_step.csv`）或清单中的一个哈希、删除一个结果、加一个额外结果、模拟重跑输出不一致，`--verify` 都返回非零；原文件与清单保持原样。故意改结果做实验后，请用 `git restore results` 或重跑 `reproduce` 恢复，不要用 `--verify` 指望它修复。
- 完整语义、实现与测试见 [docs/report.md](docs/report.md) 第 8 节、[docs/sensor.md](docs/sensor.md) 第 8 节与 `src/dc_motor_lab/reproducibility.py`。

运行全部测试：

```powershell
.\.venv\Scripts\python.exe -m pytest -q
```

版本输出应为：

```text
dc-motor-control-lab 1.0.0rc1
```

## 说明

- 本项目是个人自学仿真项目，不含硬件实测。
- 电机参数明确标为教学用标称参数，不冒充实测数据；来源和假设见 [docs/model.md](docs/model.md)。
- 离散 PID、指标定义、整定依据与局限见 [docs/controller.md](docs/controller.md)。
- 限幅/anti-windup 与负载扰动实验的条件、机制解释与局限见 [docs/engineering.md](docs/engineering.md)。
- 采样周期/一拍测量延迟、尾窗峰峰值与调节时间口径修订见 [docs/digital.md](docs/digital.md)。
- K/τ 参数摄动、固定增益鲁棒性边界、2 拍振荡与抽样别名见 [docs/robustness.md](docs/robustness.md)。
- 测量噪声/编码器量化、尾窗施加电压/相邻更新电压差定义、σ = 1 调节时间脆弱性与局限见 [docs/sensor.md](docs/sensor.md)。
- 完整作品报告、各周结果综合、复现/校验语义与 W8 计划见 [docs/report.md](docs/report.md)；许可见 [LICENSE](LICENSE)（MIT）。
- **CI 尚未运行**：当前授权缺 `workflow` scope，workflow 已在本地 `ci/github-actions-v3` 备好但尚未推送，Issue #8 保持打开；269 项是本地测试结果，不代表远端 CI 通过。干净 clone/新环境验收已在 Windows + Python 3.13 完成两轮（[docs/acceptance.md](docs/acceptance.md)）；**正式 v1.0.0 与本人讲解复盘仍待完成**；当前最新发布是预发布 `v1.0.0-rc.1`。
- 后续实验结果会由仓库中的脚本生成，不手工编造数值。
