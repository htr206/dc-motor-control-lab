# 一阶直流电机模型

本文记录 `v1.0` 主线使用的教学用一阶模型：它从哪里来、有哪些假设、参数是多少、代码如何实现，以及怎么确认它没有写错。

对应代码：`src/dc_motor_lab/model.py`；对应测试：`tests/test_model.py`、`tests/test_experiments.py`。

> 状态：模型、参数和开环阶跃仿真已完成（2026-12-29）。所有参数都是**教学用标称值，不是实测数据**。

## 1. 假设与适用范围

采用电枢控制的他励直流电机，并做以下简化：

1. 忽略电枢电感 $L_a$：电气时间常数远小于机械时间常数，先把一阶机械动态看清楚。
2. 磁通恒定，转矩常数 $K_t$ 与反电动势常数 $K_e$ 不随电流/转速变化；不考虑磁饱和。
3. 粘性摩擦和风阻合并为一个常数阻尼系数 $B$，不单独建模静摩擦、齿槽或死区。
4. 轴系看作单一刚体惯量 $J$，不考虑弹性轴、间隙和传动比。
5. 负载转矩 $T_L$ 是外部输入；在后续扰动实验中按阶跃加入。
6. 只在工作点附近使用这个线性模型；不描述大电流、饱和、快速换向等强非线性过程。

这些简化让我们可以在 8 周自学中把“建模 → 控制器 → 指标 → 复现”链路走完。它们也是结果解释的边界：**不能把这个模型当成某台真实电机的精确数字孪生。**

## 2. 从物理方程到一阶传递函数

电枢回路（忽略电感）：

$$
u = R_a i_a + K_e \omega
$$

机械运动方程：

$$
J \frac{d\omega}{dt} = K_t i_a - B\omega - T_L
$$

从电枢方程解出 $i_a=(u-K_e\omega)/R_a$ 并代入机械方程：

$$
\frac{J R_a}{D}\frac{d\omega}{dt}+\omega
=\frac{K_t}{D}u-\frac{R_a}{D}T_L,
\qquad D=R_a B+K_t K_e
$$

令

$$
\tau=\frac{J R_a}{D},\qquad
K=\frac{K_t}{D},\qquad
K_L=\frac{R_a}{D},
$$

得到代码中使用的连续时间方程：

$$
\boxed{\tau\,\frac{d\omega}{dt}+\omega=K u-K_L T_L}
$$

当 $T_L=0$ 时，从电压到转速的传递函数为：

$$
G(s)=\frac{\Omega(s)}{U(s)}=\frac{K}{\tau s+1}
$$

若从负载转矩看转速，同一对象还满足：

$$
\frac{\Omega(s)}{T_L(s)}=-\frac{K_L}{\tau s+1}.
$$

因此，恒定电压下达到稳态时（$d\omega/dt=0$）：

$$
\omega_{\mathrm{ss}}=K u-K_L T_L.
$$

这个式子会在后面的负载扰动实验里反复用到：电压一定时，负载转矩会让稳态转速按 $K_L T_L$ 下降。

## 3. 标称参数

### 3.1 等效物理参数（教学用）

| 符号 | 含义 | 数值 | 单位 |
|---|---|---:|---|
| $R_a$ | 电枢电阻 | 0.4 | Ω |
| $L_a$ | 电枢电感 | 忽略 | H |
| $K_e$ | 反电动势常数 | 0.04 | V·s/rad |
| $K_t$ | 转矩常数 | 0.04 | N·m/A |
| $B$ | 等效粘性阻尼 | 0.001 | N·m·s/rad |
| $J$ | 等效转动惯量 | 0.00125 | kg·m² |

在 SI 单位下取 $K_t=K_e=0.04$，符合理想直流电机转矩/反电动势常数的关系。上表数值是为了让时间尺度适合教学演示而选定的，**不是对某台实际电机的测量结果**，也没有经过参数辨识。

### 3.2 由物理参数推导出的模型参数

$D=R_aB+K_tK_e=0.002$，于是：

| 符号 | 含义 | 数值 | 单位 | 来源 |
|---|---|---:|---|---|
| $K$ | 稳态速度增益 | 20 | (rad/s)/V | $K_t/D$ |
| $\tau$ | 机械时间常数 | 0.25 | s | $J R_a/D$ |
| $K_L$ | 单位负载转矩造成的稳态转速下降 | 200 | (rad/s)/(N·m) | $R_a/D$ |
| $u_{\max}$ | 对称电压限幅 | 12 | V | 教学用执行器约束 |

代码里 `FirstOrderMotor` 的默认值就是这四个数；`NOMINAL_MOTOR = FirstOrderMotor()` 是项目默认标称对象。

> 选 $u_{\max}=12\ \mathrm{V}$ 是为了让控制器有调节余量：例如 $u=6\ \mathrm{V}$ 对应无负载稳态 $120\ \mathrm{rad/s}\approx 1146\ \mathrm{rpm}$；加上 $0.02\ \mathrm{N\cdot m}$ 负载后只需约 $6.2\ \mathrm{V}$ 就能维持同样转速。

尚未固定的量：闭环目标转速、采样周期 $T_s$、PID 参数、性能指标阈值。它们会在控制设计和整定阶段给出依据；这属于“先建模、再整定”，不是没有想清楚。

## 4. 开环阶跃响应

从静止 $\omega(0)=0$ 开始，在 $t\ge0$ 施加恒定电压 $u$ 且 $T_L=0$：

$$
\omega(t)=K u\left(1-e^{-t/\tau}\right).
$$

如果初始转速为 $\omega_0$，或负载为常数 $T_L$，通解是：

$$
\omega(t)=\omega_{\mathrm{ss}}+(\omega_0-\omega_{\mathrm{ss}})e^{-t/\tau},
\qquad \omega_{\mathrm{ss}}=K u-K_L T_L.
$$

`FirstOrderMotor.step_response()` 直接计算这个解析解；`discrete_step()` 则用于后续采样控制。

### 4.1 标称校验点（$u=6\ \mathrm{V}$）

| 检查 | 理论值 | 代码/测试结果 | 证据 |
|---|---:|---|---|
| $t=0$ | 0 rad/s | 0 rad/s | `test_step_response_starts_at_zero_and_reaches_final_value` |
| 稳态 $t\to\infty$ | $K u=120$ rad/s | 120 rad/s（解析稳态） | `test_steady_state_speed_is_K_times_voltage` |
| $t=\tau=0.25$ s | $120(1-e^{-1})=75.854$ rad/s（63.212%） | 75.854 rad/s | `test_step_response_at_one_time_constant_is_63_2_percent` |
| $t=6\tau=1.5$ s | $120(1-e^{-6})=119.703$ rad/s（99.752%） | 119.703 rad/s | `open-loop` 命令输出 |
| $t=20\tau=5$ s | 与 120 rad/s 的相对误差 $<10^{-6}$ | 通过 | `test_step_response_starts_at_zero_and_reaches_final_value` |
| 带 $0.02\ \mathrm{N\cdot m}$ 负载的稳态 | $120-200\times0.02=116$ rad/s | 116 rad/s | `test_load_torque_reduces_steady_state_speed_by_load_gain` |

开环响应图见 [results/open_loop_step.png](../results/open_loop_step.png)；图中虚线是理论稳态值，圆点是 $t=\tau$ 时的 63.2% 点。

### 4.2 复现命令

在项目根目录运行：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab open-loop
.\.venv\Scripts\python.exe -m pytest tests/test_model.py tests/test_experiments.py -q
```

第一条命令会重写：

- `results/open_loop_step.png`
- `results/open_loop_step.csv`（列：`time_s`, `voltage_V`, `speed_rad_s`, `speed_rpm`）

## 5. 数字实现：精确零阶保持（ZOH）离散递推

后续控制器按固定周期 $T_s$ 采样，并假设两次采样之间电压保持不变。对一阶线性模型，可以精确求出这一小段时间内的状态变化：

$$
\omega[k+1]
=e^{-T_s/\tau}\omega[k]
+\left(1-e^{-T_s/\tau}\right)
\left(K u[k]-K_L T_L[k]\right).
$$

代码中的 `FirstOrderMotor.discrete_step(omega, voltage, dt, load_torque=...)` 就是上式。这样做的原因：

- 不用欧拉法近似，不会因为 $T_s$ 相对 $\tau$ 较大而引入额外积分误差；
- 后面的采样周期对比实验里，可以只改变 $T_s$ 而不必同时担心数值积分精度；
- 测试中，$dt=0.01\ \mathrm{s}$、100 步的离散结果与解析阶跃响应一致到 $10^{-12}$ 量级。

电压限幅由 `clip_voltage()` 单独完成：模型本身不会自动“偷偷”限幅，后续闭环会明确先对控制器输出做 $\pm u_{\max}$ 限幅再送入模型。开环实验也要求调用者保证 $|u|\le u_{\max}$，否则抛出 `ValueError`。

## 6. 明确不包含的内容

以下内容不在 `v1.0` 的模型范围内：

- 二阶电学—机械模型（保留 $L_a$）和状态观测器；
- 参数辨识、实验数据拟合和不确定参数区间；
- 磁饱和、齿槽转矩、静摩擦、死区、温度漂移；
- 真实电机、驱动器、PWM、编码器量化或硬件在环。

这些是 v1.0 之后可以继续做的扩展。现阶段先把一阶对象、离散控制和可复现证据做完整。
