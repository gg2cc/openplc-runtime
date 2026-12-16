# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Autonomy®

"""Validate and stage locally compiled Runtime v4 artifacts before stopping the PLC."""

from __future__ import annotations

import hashlib
import os
import platform
import shutil
import struct
import tempfile
import zipfile
from pathlib import Path

from webserver import hmi_upload

PROGRAM = "local-build/program.so"
HMI = "local-build/hmi.so"
ABI = "local-build/runtime-abi.sha256"
ABI_FILES = (
    "core/strucpp_runtime/runtime_v4_entry.cpp",
    "core/strucpp_runtime/retain_probe.cpp",
    "core/src/plc_app/python_loader.c",
    "core/src/plc_app/include/iec_python.h",
    "core/src/plc_app/task_policy.h",
    "core/src/plc_app/image_table_id.h",
    "core/src/lib/plc_image_types.h",
    "core/src/drivers/plugin_types.h",
    "core/src/drivers/plugins/native/hmi/hmi_codec.c",
    "core/src/drivers/plugins/native/hmi/hmi_codec.h",
    "core/src/drivers/plugins/native/hmi/hmi_host.c",
    "core/src/drivers/plugins/native/hmi/hmi_values.c",
    "core/src/drivers/plugins/native/hmi/hmi_values.h",
    "core/src/drivers/plugins/native/hmi/hmi_wire.c",
    "core/src/drivers/plugins/native/hmi/hmi_wire.h",
)


class PrecompiledUploadError(ValueError):
    pass


def runtime_source_abi(runtime_root: Path) -> str:
    digest = hashlib.sha256()
    for name in ABI_FILES:
        digest.update(name.encode("utf-8") + b"\0")
        digest.update((runtime_root / name).read_bytes())
        digest.update(b"\0")
    return digest.hexdigest()


def _check_aarch64_shared_object(path: Path) -> None:
    with path.open("rb") as binary:
        header = binary.read(64)
    if (
        len(header) != 64
        or header[:6] != b"\x7fELF\x02\x01"
        or struct.unpack_from("<HH", header, 16) != (3, 183)
    ):
        raise PrecompiledUploadError(f"{path.name} is not a 64-bit AArch64 ELF shared object")


def stage(
    zip_file,
    extracted: list[tuple[zipfile.ZipInfo, str]],
    plan: hmi_upload.HmiPlan,
    staging_dir: Path,
) -> tuple[Path, Path | None]:
    """Stage an upload and its HMI seal; callers must finish this before stopping the PLC."""
    if platform.machine().lower() not in ("aarch64", "arm64"):
        raise PrecompiledUploadError("Precompiled programs require an AArch64 runtime")
    names = [name for _, name in extracted]
    if len(names) != len(set(names)):
        raise PrecompiledUploadError("Duplicate paths in precompiled upload")
    if any(name == "vpp_plugins.conf" or name.startswith("vpp_plugin/") for name in names):
        raise PrecompiledUploadError("Locally compiled VPP drivers are not supported")
    artifacts = {name: info for info, name in extracted if name.startswith("local-build/")}
    expected = {PROGRAM, ABI}
    if plan.action is hmi_upload.HmiAction.INSTALL:
        expected.add(HMI)
    if set(artifacts) != expected:
        raise PrecompiledUploadError("Precompiled upload has missing or unexpected binary artifacts")

    program = staging_dir / "program.so"
    hmi_dir: Path | None = None
    with zipfile.ZipFile(zip_file, "r") as archive:
        if artifacts[ABI].file_size != 64:
            raise PrecompiledUploadError("Invalid runtime source ABI digest")
        digest = archive.read(artifacts[ABI]).decode("ascii", errors="replace")
        if digest != runtime_source_abi(Path.cwd()):
            raise PrecompiledUploadError("Editor and runtime build sources do not match")
        with archive.open(artifacts[PROGRAM]) as source, program.open("wb") as target:
            shutil.copyfileobj(source, target, 1024 * 1024)
        _check_aarch64_shared_object(program)
        if plan.action is hmi_upload.HmiAction.INSTALL:
            hmi_dir = staging_dir / "hmi"
            hmi_dir.mkdir()
            plugin = hmi_dir / "libhmi_plugin.so"
            with archive.open(artifacts[HMI]) as source, plugin.open("wb") as target:
                shutil.copyfileobj(source, target, 1024 * 1024)
            _check_aarch64_shared_object(plugin)
            client_dir = hmi_dir / "client"
            client_dir.mkdir()
            sealed = [plugin]
            for info, name in extracted:
                if hmi_upload.is_client_file(name):
                    dest = client_dir / Path(name).name
                    with archive.open(info) as source, dest.open("wb") as target:
                        shutil.copyfileobj(source, target, 1024 * 1024)
                    sealed.append(dest)
            lines = []
            for path in sealed:
                digest = hashlib.sha256()
                with path.open("rb") as content:
                    for chunk in iter(lambda: content.read(1024 * 1024), b""):
                        digest.update(chunk)
                lines.append(f"{digest.hexdigest()}  {path.relative_to(hmi_dir).as_posix()}\n")
            (hmi_dir / "hmi.seal").write_text("".join(lines), encoding="utf-8")
    return program, hmi_dir


def install_artifacts(
    staged_program: Path, staged_hmi: Path | None, action: hmi_upload.HmiAction, build_dir: Path
) -> None:
    """Replace the program and HMI together, restoring both if an installation rename fails."""
    if action is hmi_upload.HmiAction.INSTALL and staged_hmi is None:
        raise PrecompiledUploadError("HMI binary was not staged")
    previous_programs = list(build_dir.glob("libplc_*.so*"))
    if any(path.is_symlink() or not path.is_file() for path in previous_programs):
        raise PrecompiledUploadError("A previous PLC library is not a regular file")
    hmi = build_dir / "hmi"
    if action is not hmi_upload.HmiAction.KEEP and hmi.is_symlink():
        raise PrecompiledUploadError("The installed HMI directory is a symbolic link")

    backup = Path(tempfile.mkdtemp(prefix=".previous-deployment-", dir=build_dir))
    moved: list[tuple[Path, Path]] = []
    installed_program = installed_hmi = False
    try:
        for previous in previous_programs:
            saved = backup / previous.name
            os.replace(previous, saved)
            moved.append((previous, saved))
        if action is not hmi_upload.HmiAction.KEEP and hmi.exists():
            saved = backup / "hmi"
            os.replace(hmi, saved)
            moved.append((hmi, saved))
        os.replace(staged_program, build_dir / "libplc_local.so")
        installed_program = True
        if action is hmi_upload.HmiAction.INSTALL and staged_hmi is not None:
            os.replace(staged_hmi, hmi)
            installed_hmi = True
    except OSError as error:
        try:
            if installed_hmi:
                shutil.rmtree(hmi)
            if installed_program:
                (build_dir / "libplc_local.so").unlink()
            for original, saved in reversed(moved):
                os.replace(saved, original)
        except OSError as restore_error:
            raise OSError(
                f"Deployment restore failed; previous files remain in {backup}: {restore_error}"
            ) from error
        shutil.rmtree(backup)
        raise
    shutil.rmtree(backup)
