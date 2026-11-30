from pathlib import Path

import pytest
from pytest import MonkeyPatch

from webserver.plcapp_management import update_plugin_configurations
from webserver.plugin_config_model import PluginsConfiguration, PluginType


@pytest.mark.parametrize("conf_exists", [False, True], ids=["missing-conf", "empty-conf"])
@pytest.mark.parametrize("enabled", [True, False], ids=["enabled-io", "disabled-io"])
@pytest.mark.parametrize("existing_config", [True, False], ids=["existing-config", "defaults"])
def test_upload_preserves_configless_plugin_state(
    tmp_path: Path,
    monkeypatch: MonkeyPatch,
    conf_exists: bool,
    enabled: bool,
    existing_config: bool,
) -> None:
    monkeypatch.chdir(tmp_path)
    if conf_exists:
        (tmp_path / "core" / "generated" / "conf").mkdir(parents=True)
    binary_dir = tmp_path / "build" / "plugins"
    binary_dir.mkdir(parents=True)
    (binary_dir / "huiz_3562_io.so").touch()
    (binary_dir / "libcan_plugin.so").touch()
    config_path = tmp_path / ("plugins.conf" if existing_config else "plugins_default.conf")
    config_path.write_text(
        f"huiz_amr_io,./build/plugins/huiz_3562_io.so,{int(enabled)},1,\n"
        "can,./build/plugins/libcan_plugin.so,1,1,./build/plugins/can.json\n"
    )

    for _ in range(2):
        update_plugin_configurations()
        installed = PluginsConfiguration.from_file()
        hardware = installed.get_plugin("huiz_amr_io")
        assert hardware is not None
        assert hardware.enabled is enabled
        assert hardware.plugin_type == PluginType.NATIVE
        assert hardware.config_path == ""
        can = installed.get_plugin("can")
        assert can is not None and not can.enabled
