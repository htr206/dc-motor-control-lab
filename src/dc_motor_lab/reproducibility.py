"""全量复现所需的固定实验顺序、结果文件清单与 SHA-256 工具。

``results/SHA256SUMS.txt`` 每行是 ``<sha256>  <filename>``，按文件名排序。
它由 ``python -m dc_motor_lab reproduce`` 生成。``reproduce --verify`` 先核对
已有结果文件是否仍与清单一致，再在临时目录重跑全部实验并与清单比较；任何
不一致都不改写已有结果或清单。清单只覆盖输出目录顶层的 ``.csv`` 与
``.png`` 文件，避免把 ``.gitkeep`` 或子目录里的探索输出混进来。
"""

from __future__ import annotations

import hashlib
from pathlib import Path

MANIFEST_NAME = "SHA256SUMS.txt"
RESULT_SUFFIXES = {".csv", ".png"}

# 顺序就是 `reproduce` 运行顺序；每个命令均使用自身默认参数。
REPRODUCTION_COMMANDS: tuple[str, ...] = (
    "open-loop",
    "closed-loop",
    "compare-controllers",
    "anti-windup",
    "load-disturbance",
    "sampling-delay",
    "parameter-sweep",
    "noise-quantization",
)

# 8 个命令的全部正式结果（23 个文件）。新增实验时要同时更新这里。
EXPECTED_RESULT_FILES: tuple[str, ...] = (
    "closed_loop_step.csv",
    "closed_loop_step.png",
    "controller_step_comparison.png",
    "controller_step_metrics.csv",
    "load_disturbance.png",
    "load_disturbance_metrics.csv",
    "load_disturbance_traces.csv",
    "noise_quantization.png",
    "noise_quantization_metrics.csv",
    "noise_quantization_replicates.csv",
    "noise_quantization_traces.csv",
    "noise_quantization_traces.png",
    "open_loop_step.csv",
    "open_loop_step.png",
    "parameter_sweep.png",
    "parameter_sweep_metrics.csv",
    "parameter_sweep_traces.csv",
    "parameter_sweep_traces.png",
    "sampling_delay.png",
    "sampling_delay_metrics.csv",
    "sampling_delay_traces.csv",
    "saturation_antiwindup.png",
    "saturation_antiwindup_metrics.csv",
)


def result_files(output_dir: str | Path) -> list[Path]:
    """返回输出目录顶层的结果文件 ``.csv`` / ``.png``，按文件名排序。"""
    directory = Path(output_dir)
    if not directory.is_dir():
        raise FileNotFoundError(f"结果目录不存在：{directory}")
    files = [
        path
        for path in directory.iterdir()
        if path.is_file() and path.suffix.lower() in RESULT_SUFFIXES
    ]
    return sorted(files, key=lambda path: path.name)


def sha256_file(path: str | Path) -> str:
    """流式计算单个文件的 SHA-256 十六进制摘要。"""
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def build_manifest(output_dir: str | Path) -> dict[str, str]:
    """计算输出目录顶层全部结果文件的 ``{filename: sha256}``。"""
    return {path.name: sha256_file(path) for path in result_files(output_dir)}


def render_manifest(entries: dict[str, str]) -> str:
    """把 ``{filename: sha256}`` 渲染成按文件名排序的 SHA-256 清单文本。"""
    lines = []
    for name in sorted(entries):
        digest = entries[name]
        if len(digest) != 64 or any(char not in "0123456789abcdef" for char in digest):
            raise ValueError(f"非法 SHA-256 摘要（{name}）：{digest!r}")
        if any(separator in name for separator in ("/", "\\", "\n", "\r")):
            raise ValueError(f"清单文件名不能包含路径分隔符或换行：{name!r}")
        lines.append(f"{digest}  {name}\n")
    return "".join(lines)


def write_manifest(
    output_dir: str | Path,
    path: str | Path | None = None,
) -> Path:
    """写出 ``SHA256SUMS.txt``（UTF-8、LF、末尾换行），返回其路径。"""
    directory = Path(output_dir)
    manifest_path = directory / MANIFEST_NAME if path is None else Path(path)
    manifest_path.parent.mkdir(parents=True, exist_ok=True)
    entries = build_manifest(directory)
    text = render_manifest(entries)
    with manifest_path.open("w", encoding="utf-8", newline="\n") as handle:
        handle.write(text)
    return manifest_path


def read_manifest(path: str | Path) -> dict[str, str]:
    """读取 SHA-256 清单并校验格式；返回 ``{filename: sha256}``。"""
    manifest_path = Path(path)
    if not manifest_path.is_file():
        raise FileNotFoundError(f"找不到 SHA-256 清单：{manifest_path}")
    entries: dict[str, str] = {}
    for line_number, raw_line in enumerate(
        manifest_path.read_text(encoding="utf-8").splitlines(), start=1
    ):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split(None, 1)
        if len(parts) != 2:
            raise ValueError(
                f"{manifest_path} 第 {line_number} 行格式应为 '<sha256>  <filename>'"
            )
        digest, name = parts[0].lower(), parts[1].strip()
        if len(digest) != 64 or any(char not in "0123456789abcdef" for char in digest):
            raise ValueError(f"{manifest_path} 第 {line_number} 行 SHA-256 摘要非法")
        if not name or any(separator in name for separator in ("/", "\\", "\n", "\r")):
            raise ValueError(f"{manifest_path} 第 {line_number} 行文件名非法")
        if name in entries:
            raise ValueError(f"{manifest_path} 第 {line_number} 行文件名重复：{name}")
        entries[name] = digest
    if not entries:
        raise ValueError(f"{manifest_path} 中没有任何校验条目")
    return entries


def diff_manifest(
    expected: dict[str, str],
    actual: dict[str, str],
) -> list[str]:
    """比较期望与实际清单，返回可读的差异列表；空列表表示完全一致。"""
    problems: list[str] = []
    for name in sorted(set(expected) | set(actual)):
        if name not in expected:
            problems.append(f"unexpected: {name}")
        elif name not in actual:
            problems.append(f"missing: {name}")
        elif expected[name] != actual[name]:
            problems.append(f"changed: {name}")
    return problems
