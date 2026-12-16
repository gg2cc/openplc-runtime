# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Autonomy®

from __future__ import annotations

import hashlib
import io
import struct
import zipfile
from pathlib import Path

import pytest

from webserver import hmi_upload, precompiled_upload


def _elf(machine: int = 183) -> bytes:
    data = bytearray(64)
    data[:6] = b"\x7fELF\x02\x01"
    struct.pack_into("<HH", data, 16, 3, machine)
    return bytes(data)


def _archive(entries: list[tuple[str, bytes]]) -> tuple[io.BytesIO, list[tuple[zipfile.ZipInfo, str]]]:
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w") as archive:
        for name, value in [*entries, (precompiled_upload.ABI, b"a" * 64)]:
            archive.writestr(name, value)
    buffer.seek(0)
    with zipfile.ZipFile(buffer) as archive:
        extracted = [(info, info.filename) for info in archive.infolist()]
    return buffer, extracted


@pytest.fixture(autouse=True)
def runtime_abi(monkeypatch) -> None:
    monkeypatch.setattr(precompiled_upload, "runtime_source_abi", lambda _root: "a" * 64)


def test_stages_hmi_and_seals_uploaded_bytes(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setattr(precompiled_upload.platform, "machine", lambda: "aarch64")
    client = b"<html>hmi</html>"
    archive, files = _archive(
        [
            (precompiled_upload.PROGRAM, _elf()),
            (precompiled_upload.HMI, _elf()),
            ("hmi/client/index.html", client),
        ]
    )
    program, hmi = precompiled_upload.stage(
        archive, files, hmi_upload.HmiPlan(hmi_upload.HmiAction.INSTALL), tmp_path
    )
    assert program.read_bytes() == _elf()
    assert hmi is not None
    assert (hmi / "client" / "index.html").read_bytes() == client
    seal = (hmi / "hmi.seal").read_text()
    assert f"{hashlib.sha256(client).hexdigest()}  client/index.html\n" in seal


@pytest.mark.parametrize(
    "entries",
    [
        [(precompiled_upload.PROGRAM, _elf(62))],
        [(precompiled_upload.PROGRAM, b"not an elf")],
        [(precompiled_upload.PROGRAM, _elf()), (precompiled_upload.PROGRAM, _elf())],
        [(precompiled_upload.PROGRAM, _elf()), ("vpp_plugins.conf", b"driver")],
    ],
)
def test_rejects_invalid_or_unsupported_artifacts(tmp_path: Path, monkeypatch, entries) -> None:
    monkeypatch.setattr(precompiled_upload.platform, "machine", lambda: "aarch64")
    archive, files = _archive(entries)
    with pytest.raises(precompiled_upload.PrecompiledUploadError):
        precompiled_upload.stage(
            archive, files, hmi_upload.HmiPlan(hmi_upload.HmiAction.KEEP), tmp_path
        )


def test_install_rolls_back_the_previous_program_if_the_swap_fails(tmp_path: Path, monkeypatch) -> None:
    old = tmp_path / "libplc_old.so"
    old.write_bytes(b"old")
    staged = tmp_path / "staged.so"
    staged.write_bytes(b"new")
    replace = precompiled_upload.os.replace

    def fail_new(source, destination):
        if Path(source) == staged:
            raise OSError("swap failed")
        replace(source, destination)

    monkeypatch.setattr(precompiled_upload.os, "replace", fail_new)
    with pytest.raises(OSError, match="swap failed"):
        precompiled_upload.install_artifacts(staged, None, hmi_upload.HmiAction.KEEP, tmp_path)
    assert old.read_bytes() == b"old"
    assert not (tmp_path / "libplc_local.so").exists()


def test_install_restores_program_and_hmi_if_hmi_swap_fails(tmp_path: Path, monkeypatch) -> None:
    old = tmp_path / "libplc_old.so"
    old.write_bytes(b"old program")
    old_hmi = tmp_path / "hmi"
    old_hmi.mkdir()
    (old_hmi / "old").write_bytes(b"old hmi")
    staged = tmp_path / "staged.so"
    staged.write_bytes(b"new program")
    staged_hmi = tmp_path / "staged-hmi"
    staged_hmi.mkdir()
    replace = precompiled_upload.os.replace

    def fail_hmi(source, destination):
        if Path(source) == staged_hmi:
            raise OSError("HMI swap failed")
        replace(source, destination)

    monkeypatch.setattr(precompiled_upload.os, "replace", fail_hmi)
    with pytest.raises(OSError, match="HMI swap failed"):
        precompiled_upload.install_artifacts(staged, staged_hmi, hmi_upload.HmiAction.INSTALL, tmp_path)
    assert old.read_bytes() == b"old program"
    assert (old_hmi / "old").read_bytes() == b"old hmi"
    assert not (tmp_path / "libplc_local.so").exists()


def test_refuses_a_mismatched_runtime_abi(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setattr(precompiled_upload.platform, "machine", lambda: "aarch64")
    monkeypatch.setattr(precompiled_upload, "runtime_source_abi", lambda _root: "b" * 64)
    archive, files = _archive([(precompiled_upload.PROGRAM, _elf())])
    with pytest.raises(precompiled_upload.PrecompiledUploadError, match="do not match"):
        precompiled_upload.stage(
            archive, files, hmi_upload.HmiPlan(hmi_upload.HmiAction.KEEP), tmp_path
        )
