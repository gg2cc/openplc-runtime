# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Autonomy®

import io
import struct
import zipfile
from pathlib import Path

import pytest

from webserver import precompiled_upload


def _elf(machine=183):
    data = bytearray(64)
    data[:6] = b"\x7fELF\x02\x01"
    struct.pack_into("<HH", data, 16, 3, machine)
    return bytes(data)


def _upload(entries):
    from webserver import app as app_module

    blob = io.BytesIO()
    with zipfile.ZipFile(blob, "w") as archive:
        for name, value in entries.items():
            archive.writestr(name, value)
    blob.seek(0)
    with app_module.app.test_request_context(
        "/api/upload-precompiled",
        method="POST",
        data={"file": (blob, "program.zip")},
        content_type="multipart/form-data",
    ):
        return app_module.handle_upload_precompiled({})


class _Runtime:
    def __init__(self):
        self.state = "RUNNING"
        self.stops = 0

    def status_plc(self):
        return f"STATUS:{self.state}\n"

    def stop_plc(self):
        self.stops += 1
        self.state = "STOPPED"

    def reset_crash_tracking(self):
        pass


@pytest.fixture
def deployment(tmp_path: Path, monkeypatch):
    from webserver import app as app_module

    monkeypatch.chdir(tmp_path)
    (tmp_path / "core" / "generated").mkdir(parents=True)
    (tmp_path / "build").mkdir()
    (tmp_path / "build" / "libplc_old.so").write_bytes(b"old")
    runtime = _Runtime()
    monkeypatch.setattr(app_module, "runtime_manager", runtime)
    monkeypatch.setattr(precompiled_upload.platform, "machine", lambda: "aarch64")
    monkeypatch.setattr(precompiled_upload, "runtime_source_abi", lambda _root: "a" * 64)
    for name in (
        "apply_vpp_plugin_conf",
        "apply_retain_conf",
        "apply_image_conf",
        "update_plugin_configurations",
        "stage_project_snapshot",
    ):
        monkeypatch.setattr(app_module, name, lambda *args, **kwargs: "")
    monkeypatch.setattr(app_module.etherdog_manager, "apply_busconfig", lambda _path: None)
    monkeypatch.setattr(app_module.project_snapshot, "clear", lambda: None)
    monkeypatch.setattr(app_module.project_snapshot, "promote", lambda: None)
    monkeypatch.setattr(app_module, "run_compile", lambda *args, **kwargs: pytest.fail("remote build"))
    app_module.build_state.clear()
    return tmp_path, runtime


def _program(machine=183):
    return {
        "generated.hpp": "",
        precompiled_upload.PROGRAM: _elf(machine),
        precompiled_upload.ABI: "a" * 64,
        "hmi/manifest.json": '{"format":2}',
        "hmi/src/access.c": "",
        "hmi/client/index.html": "<html>",
        precompiled_upload.HMI: _elf(),
    }


def test_invalid_binary_does_not_stop_or_replace_program(deployment):
    root, runtime = deployment
    result = _upload(_program(machine=62))
    assert "AArch64" in result["UploadFileFail"]
    assert runtime.stops == 0
    assert (root / "build" / "libplc_old.so").read_bytes() == b"old"


def test_installs_program_and_hmi_after_stop_without_remote_compilation(deployment):
    root, runtime = deployment
    result = _upload(_program())
    assert result["UploadFileFail"] == ""
    assert result["CompilationStatus"] == "SUCCESS"
    assert runtime.stops == 1
    assert (root / "build" / "libplc_local.so").read_bytes() == _elf()
    assert not (root / "build" / "libplc_old.so").exists()
    assert (root / "build" / "hmi" / "libhmi_plugin.so").read_bytes() == _elf()
    assert (root / "build" / "hmi" / "hmi.seal").exists()


def test_unknown_plc_status_does_not_replace_program(deployment):
    root, runtime = deployment
    runtime.state = "UNKNOWN"
    result = _upload(_program())
    assert result["CompilationStatus"] == "FAILED"
    assert runtime.stops == 0
    assert (root / "build" / "libplc_old.so").read_bytes() == b"old"
    assert not (root / "build" / "libplc_local.so").exists()


def test_failed_install_discards_staged_snapshot(deployment, monkeypatch):
    from webserver import app as app_module

    discarded = []

    def fail_install(*args):
        raise OSError("failed")

    monkeypatch.setattr(app_module.project_snapshot, "discard_staged", lambda: discarded.append(True))
    monkeypatch.setattr(precompiled_upload, "install_artifacts", fail_install)
    result = _upload(_program())
    assert result["CompilationStatus"] == "FAILED"
    assert discarded == [True]


def test_start_is_busy_while_an_upload_is_in_progress(deployment):
    from webserver import app as app_module

    assert app_module._upload_lock.acquire(blocking=False)
    try:
        assert app_module.handle_start_plc({}) == {"status": "COMMAND:BUSY"}
    finally:
        app_module._upload_lock.release()
