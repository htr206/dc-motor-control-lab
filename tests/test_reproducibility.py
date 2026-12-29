"""SHA-256 清单与结果清点的单元测试。"""

from __future__ import annotations

import hashlib
from pathlib import Path

import pytest

from dc_motor_lab.reproducibility import (
    EXPECTED_RESULT_FILES,
    MANIFEST_NAME,
    REPRODUCTION_COMMANDS,
    build_manifest,
    diff_manifest,
    read_manifest,
    render_manifest,
    result_files,
    sha256_file,
    write_manifest,
)

ALPHA = "a" * 64
BETA = "b" * 64
GAMMA = "c" * 64
DELTA = "d" * 64


def test_expected_result_inventory_is_complete_unique_and_sorted() -> None:
    assert len(REPRODUCTION_COMMANDS) == 8
    assert len(EXPECTED_RESULT_FILES) == 23
    assert len(set(EXPECTED_RESULT_FILES)) == 23
    assert list(EXPECTED_RESULT_FILES) == sorted(EXPECTED_RESULT_FILES)
    assert all(name.endswith((".csv", ".png")) for name in EXPECTED_RESULT_FILES)
    assert [name for name in EXPECTED_RESULT_FILES if name.startswith("noise_quantization")] == [
        "noise_quantization.png",
        "noise_quantization_metrics.csv",
        "noise_quantization_replicates.csv",
        "noise_quantization_traces.csv",
        "noise_quantization_traces.png",
    ]


def test_result_files_selects_only_top_level_csv_and_png_sorted(tmp_path: Path) -> None:
    (tmp_path / "b.csv").write_bytes(b"beta")
    (tmp_path / "a.png").write_bytes(b"png")
    (tmp_path / "SHA256SUMS.txt").write_text("not a result\n", encoding="utf-8")
    (tmp_path / ".gitkeep").write_bytes(b"")
    (tmp_path / "notes.txt").write_text("ignore", encoding="utf-8")
    (tmp_path / "sub").mkdir()
    (tmp_path / "sub" / "nested.csv").write_bytes(b"nested")
    assert [path.name for path in result_files(tmp_path)] == ["a.png", "b.csv"]
    assert set(build_manifest(tmp_path)) == {"a.png", "b.csv"}
    with pytest.raises(FileNotFoundError):
        result_files(tmp_path / "missing")
    with pytest.raises(FileNotFoundError):
        build_manifest(tmp_path / "missing")


def test_sha256_file_matches_hashlib_and_is_chunked(tmp_path: Path) -> None:
    payload = b"dc-motor-control-lab\n" * 1000
    path = tmp_path / "data.bin"
    path.write_bytes(payload)
    assert sha256_file(path) == hashlib.sha256(payload).hexdigest()
    assert sha256_file(path) == hashlib.sha256(b"dc-motor-control-lab\n" * 1000).hexdigest()
    assert len(sha256_file(path)) == 64


def test_write_manifest_is_sorted_deterministic_and_excludes_itself(tmp_path: Path) -> None:
    (tmp_path / "b.csv").write_bytes(b"beta")
    (tmp_path / "a.png").write_bytes(b"png")
    (tmp_path / ".gitkeep").write_bytes(b"")
    (tmp_path / "README.txt").write_text("notes", encoding="utf-8")
    manifest = write_manifest(tmp_path)
    assert manifest == tmp_path / MANIFEST_NAME
    text = manifest.read_text(encoding="utf-8")
    expected = (
        f"{hashlib.sha256(b'png').hexdigest()}  a.png\n"
        f"{hashlib.sha256(b'beta').hexdigest()}  b.csv\n"
    )
    assert text == expected
    raw = manifest.read_bytes()
    assert b"\r" not in raw
    assert raw.endswith(b"\n")
    assert MANIFEST_NAME not in text
    assert read_manifest(manifest) == {
        "a.png": hashlib.sha256(b"png").hexdigest(),
        "b.csv": hashlib.sha256(b"beta").hexdigest(),
    }
    first = raw
    write_manifest(tmp_path)
    assert manifest.read_bytes() == first

    custom = write_manifest(tmp_path, tmp_path / "other" / "custom.sha")
    assert custom == tmp_path / "other" / "custom.sha"
    assert custom.read_text(encoding="utf-8") == expected


def test_render_manifest_rejects_bad_digest_and_unsafe_names() -> None:
    assert render_manifest({}) == ""
    with pytest.raises(ValueError):
        render_manifest({"a.csv": "abc"})
    with pytest.raises(ValueError):
        render_manifest({"a.csv": "A" * 64})
    with pytest.raises(ValueError):
        render_manifest({"a.csv": "g" * 64})
    with pytest.raises(ValueError):
        render_manifest({"ok.csv": ALPHA, "a.csv": "f" * 65})
    for name in ("dir/file.csv", "dir\\file.csv", "line\nbreak.csv"):
        with pytest.raises(ValueError):
            render_manifest({name: ALPHA})


def test_read_manifest_accepts_comments_blank_lines_and_uppercase_digest(tmp_path: Path) -> None:
    manifest = tmp_path / MANIFEST_NAME
    manifest.write_text(
        "# generated manifest\n"
        "\n"
        f"{ALPHA.upper()}  a.png\n"
        f"{BETA}\tb.csv\n",
        encoding="utf-8",
    )
    assert read_manifest(manifest) == {"a.png": ALPHA, "b.csv": BETA}
    with pytest.raises(FileNotFoundError):
        read_manifest(tmp_path / "missing.txt")


@pytest.mark.parametrize(
    "text",
    [
        "",
        "# only comments\n\n",
        f"{ALPHA}  a.csv\n{ALPHA}  a.csv\n",
        "not-a-digest  a.csv\n",
        f"{'z' * 64}  a.csv\n",
        "just-one-token\n",
        f"{ALPHA}  dir/nested.csv\n",
    ],
)
def test_read_manifest_rejects_malformed_content(tmp_path: Path, text: str) -> None:
    manifest = tmp_path / "bad.txt"
    manifest.write_text(text, encoding="utf-8")
    with pytest.raises(ValueError):
        read_manifest(manifest)


def test_diff_manifest_reports_changed_missing_and_unexpected() -> None:
    expected = {"a.csv": ALPHA, "b.csv": BETA, "c.csv": GAMMA}
    assert diff_manifest(expected, dict(expected)) == []
    actual = {"a.csv": ALPHA, "b.csv": "e" * 64, "d.csv": DELTA}
    assert diff_manifest(expected, actual) == [
        "changed: b.csv",
        "missing: c.csv",
        "unexpected: d.csv",
    ]
    assert diff_manifest({}, {"x.csv": ALPHA}) == ["unexpected: x.csv"]
    assert diff_manifest({"x.csv": ALPHA}, {}) == ["missing: x.csv"]
    assert diff_manifest({"x.csv": ALPHA}, {"x.csv": BETA}) == ["changed: x.csv"]
