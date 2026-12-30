# 干净 clone / 新环境验收记录（W8）

本文记录 W8 在**全新目录、全新虚拟环境**中按 README 从 clone 开始的验收结果，包括发现的问题与修复。原始日志保存在本机 `D:\AutomationLab\acceptance\logs\`（不随仓库分发；下面摘录关键输出与版本）。

## 1. 验收对象与环境

- 日期：2026-12-29（Asia/Shanghai）。
- 验收对象：公开仓库 `htr206/dc-motor-control-lab`，候选 tag `v1.0.0-rc.1` → commit `e14c59b`。
- 主机：Windows，Python **3.13.11**（`py -3.13`）。
- 新目录：`D:\AutomationLab\acceptance\v1.0.0-rc.1`（不是开发目录，复用不到开发目录的 `.venv`）。
- clone 方式：本机 `github.com:443` 的 HTTPS 复位（`Recv failure: Connection was reset`），因此用同一公开仓库的 SSH 通道 `ssh://git@ssh.github.com:443/htr206/dc-motor-control-lab.git`、`--branch v1.0.0-rc.1` 全新克隆。克隆得到的 `HEAD` 为 `e14c59b0bc8446a44855e7f667d3f8503aab420a`，`git describe --tags --exact-match` 为 `v1.0.0-rc.1`，初始 `git status` 干净。传输通道不影响文件内容。

## 2. 第一轮（候选版 `v1.0.0-rc.1`，修复前）

按 README 新建全新 `.venv` 后安装：

- `python -m pip install --upgrade pip`：成功，pip 25.3 → 26.3.1。
- 默认 PyPI 源安装 `-e ".[dev]"`：在下载 `numpy-2.6.0-cp313-cp313-win_amd64.whl`（14 MB）时**超过 10 分钟没有进展**，终止该次尝试。
- 改用清华镜像（与开发环境所用镜像一致，只写入该验收 `.venv` 的 `pip.ini`，未改仓库配置）：安装成功。
- 实际安装版本：`numpy 2.6.0`、`matplotlib 3.11.2`、`pytest 9.2.0`、`dc-motor-control-lab 1.0.0rc1`。
- 注意：开发环境是 `numpy 2.5.5`；全新环境按依赖范围解析到了更新的 `numpy 2.6.0`，本次测试与校验均通过（见下），但说明“依赖不锁定”会在将来带来环境漂移，详见第 4 节。

实际输出（摘录）：

```text
$ .\.venv\Scripts\python.exe -m dc_motor_lab --version
dc-motor-control-lab 1.0.0rc1

$ .\.venv\Scripts\python.exe -m pytest -q
........................................................................ [ 26%]
........................................................................ [ 53%]
........................................................................ [ 80%]
.....................................................                    [100%]
269 passed in 21.34s

$ .\.venv\Scripts\python.exe -m dc_motor_lab reproduce --verify
...
Checksum verification PASSED: all 23 result files match results\SHA256SUMS.txt both before and after a fresh rerun (SHA-256).
```

退出码：`--version` 0、`pytest` 0、`reproduce --verify` 0。`verify` 在系统临时目录从零重跑了全部 8 个实验，23 个结果与 `results/SHA256SUMS.txt` 的 SHA-256 全部一致；原 `results/` 未被改写。第一轮结论：候选版在 Windows + Python 3.13 的全新目录/全新 venv 中可按 README 运行通过。

## 2.1 第二轮：W8 分支头与合并后的 `main`（修复后）

行尾修复提交后，在 GitHub 远端重新做了一次从 clone 到 `verify` 的全流程：

- **被测提交**：`0340769e41bd0f1b395d8d0e35399306593e3f28`（`feat/w8-final-acceptance` 头，PR #16）。
- **全新目录/环境**：`D:\AutomationLab\acceptance\v1.0.0-w8`；从远端新 clone；全新 `.venv`（Python 3.13.11）；按 README 的镜像备用命令安装，实际版本 `numpy 2.6.0`、`matplotlib 3.11.2`、`pytest 9.2.0`、包 `1.0.0rc1`。
- **实际输出**：`--version` → `dc-motor-control-lab 1.0.0rc1`（exit 0）；`pytest -q` → **269 passed in 19.11s**（exit 0）；`reproduce --verify` → **PASSED**，23 个结果文件在现有目录与临时目录从零重跑均一致（exit 0）；验收后 `git status` 干净。
- **`core.autocrlf=false` 复验**：从远端以该配置 clone 到 `D:\AutomationLab\acceptance\w8-eol-off`：`results/open_loop_step.csv` 为 68,074 字节、CR=1502（强制 CRLF），`results/SHA256SUMS.txt` 为 2,117 字节、CR=0（LF）；`reproduce --verify` PASSED，工作区干净。
- **合并与树一致性**：PR #16 已合并，merge commit `253b0f9c0213b7145db1868e6b5c2a8c611cf2c2`；`main^{tree}` = PR head `^{tree}` = `381aedf1fe3c21e13733ef48843acfd45b7a7682`；`git diff 0340769 main` 为空。即第二轮验证的树就是合并后 `main` 的树（合并 commit 本身不改变树内容）。合并后在本机开发 venv 复验：`269 passed in 16.39s`、`reproduce --verify` PASSED、`git diff --exit-code` 为 0、工作区干净。
- 完整日志在本机 `D:\AutomationLab\acceptance\logs\w8-*.log`（不随仓库分发）；Issue #15 与 PR #16 评论保留了关键输出。

## 3. 发现并修复：CSV 行尾在不同 checkout 配置下会破坏校验

**现象与原因**：

- 仓库提交的 CSV blob 是 LF（因为开发机 `core.autocrlf=true`）；工作区与 `SHA256SUMS.txt` 中的哈希对应的是 **CRLF** 的 CSV 文件（Python `csv` 模块默认行尾）。
- Windows 默认 `core.autocrlf=true` 的新 clone 会把 CSV 检出为 CRLF，恰好与清单一致；但 `core.autocrlf=false` 或 Linux 风格检出的 CSV 是 LF。
- 复现：在 `v1.0.0-rc.1` 上以 `-c core.autocrlf=false` 克隆后，`results/open_loop_step.csv` 为 66,572 字节、CR=0（LF）；`reproduce --verify` 退出 **1**：

```text
Checksum verification FAILED: 13 of 23 files differ from results\SHA256SUMS.txt.
  changed: closed_loop_step.csv
  changed: controller_step_metrics.csv
  ...
  changed: saturation_antiwindup_metrics.csv
The existing result files do not match the manifest. Nothing was rerun, overwritten or added to the output directory.
```

刚好是 13 个 CSV 全部不匹配，PNG 与清单不受影响。这是**跨平台/跨 checkout 配置的可复现性缺陷**，不是数值差异。

**修复**：W8 分支新增 `.gitattributes`（commit `b89d232`）：

```gitattributes
* text=auto eol=lf
*.csv text eol=crlf
*.png binary
```

含义：源码/文档/清单在仓库与各平台工作区保持 LF；结果 CSV 无论 `core.autocrlf` 或操作系统都按 CRLF 检出（与 Python `csv` 写出字节一致）；PNG 不做文本转换。**修复只改变检出行尾策略，不修改任何 W1–W7 结果的工作区字节、数值或清单哈希。**

**修复后验证**：从 W8 分支分别以 `core.autocrlf=true` 与 `core.autocrlf=false` 做全新本地 clone：

- 两种模式均：`results/open_loop_step.csv` CR=1502（CRLF）、`README.md` CR=0（LF）、`results/SHA256SUMS.txt` CR=0（LF）。
- 两种模式运行 `reproduce --verify` 均输出 `Checksum verification PASSED ...`、退出 0。
- 另外，W8 分支的完整干净 clone/新环境结果见上面 2.1 节，以及 Issue #15 与 PR #16 评论。

## 4. 验收发现的边界与改进

1. **默认 PyPI 源慢**：README 已补充 pip 清华镜像的备用安装命令；镜像只解决下载通道，依赖范围仍由 `pyproject.toml` 决定。
2. **依赖版本漂移**：本项目未锁死 `numpy`/`matplotlib`/`pytest` 的精确版本；本次全新环境得到 `numpy 2.6.0`（开发环境 2.5.5），269 项测试与全量校验仍通过。正式版 Release Notes 会记录已验证版本；长期复现如需逐字节一致，建议按 Release Notes 安装相同版本。
3. **平台覆盖**：本次完整验收在 Windows + Python 3.13 完成；Linux/macOS 与 Python 3.11 没有做本机全量验收。行尾修复针对已知的跨平台差异；当前准备中的 CI 也只配置 Windows + Python 3.13，其他平台需以真实运行结果为准。
4. **CI 仍未运行（截至 2026-12-30）**：workflow 已在本地分支 `ci/github-actions-v3`（`9670330`，基于 `253b0f9`）备好，但 GitHub token 缺 `workflow` scope，推送被拒，Issue #8 保持打开；远端无该分支，也没有 Actions 运行记录。本记录不是 CI 记录，也不代表远端流水线通过。
5. **正式 `v1.0.0` 未发布（截至 2026-12-30）**：最新 Release 仍是预发布 `v1.0.0-rc.1`；正式版需要 CI 绿灯、最终验收与讲解复盘后再发布。

## 5. 复现本轮验收的核心命令

```powershell
git clone --branch v1.0.0-rc.1 https://github.com/htr206/dc-motor-control-lab.git dc-motor-control-lab
Set-Location dc-motor-control-lab
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m dc_motor_lab --version
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m dc_motor_lab reproduce --verify
```

> 本机验收时 `github.com:443` 的 HTTPS 连接会复位，因此实际 clone 使用了 SSH 通道（`ssh://git@ssh.github.com:443/htr206/dc-motor-control-lab.git`，或已配置 SSH key 的 `git@github.com:htr206/dc-motor-control-lab.git`）；也可以用 `gh repo clone`。文件内容与传输通道无关。若 HTTPS 可用，直接用上面的 HTTPS URL 即可。
>
> 第一轮验证的是 `--branch v1.0.0-rc.1`；第二轮验证 W8 分支时可把 `--branch` 换成 `feat/w8-final-acceptance`（PR 合并后该分支已删除），或直接 clone `main`（合并后树相同）。正式 `v1.0.0` 发布后将 `--branch` 换成 `v1.0.0`。

若默认源很慢，把安装行换成：

```powershell
.\.venv\Scripts\python.exe -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple -e ".[dev]"
```
