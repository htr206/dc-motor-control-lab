# 直流电机闭环调速实验台

用 Python 把自动控制原理中的建模、PID 和时域指标，变成一个可运行、可复现、能讲清楚的实验项目。

> 项目状态：学习进行中。当前已搭好环境与项目骨架，功能、实验和结论会随每周迭代逐步补充。

## 要解决的问题

在电压有限、存在负载扰动的情况下，怎样让直流电机的转速快速、平稳地跟踪给定值？

## 计划包含

- [ ] 直流电机一阶模型与开环阶跃响应
- [ ] 离散 PID 闭环控制，并比较 P、PI、PID
- [ ] 自动计算上升时间、超调量、调节时间、稳态误差
- [ ] 电压限幅、积分饱和与抗积分饱和（anti-windup）
- [ ] 负载转矩扰动与恢复性能
- [ ] 采样周期对比、参数摄动分析和自动化测试
- [ ] GitHub Actions 持续集成与 v1.0.0 发布

## 技术栈

Python 3.13 · NumPy · Matplotlib · pytest · Git / GitHub

## 本地运行

在项目根目录打开 PowerShell：

```powershell
.\.venv\Scripts\python.exe -m dc_motor_lab
```

也可以先激活虚拟环境：

```powershell
.\.venv\Scripts\Activate.ps1
python -m dc_motor_lab
```

当前输出应为：

```text
dc-motor-control-lab 0.1.0.dev0
```

## 说明

- 本项目是个人自学仿真项目，不含硬件实测。
- 电机参数将明确标为教学用标称参数，不冒充实测数据。
- 后续实验结果会由仓库中的脚本生成，不手工编造数值。
