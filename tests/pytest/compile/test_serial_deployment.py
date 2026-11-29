from pathlib import Path

from pytest import MonkeyPatch

from webserver.plcapp_management import update_plugin_configurations
from webserver.plugin_config_model import PluginsConfiguration, PluginType


def test_serial_upload_registers_old_install_and_disables_on_next_upload(
    tmp_path: Path, monkeypatch: MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    config_dir = tmp_path / "core" / "generated" / "conf"
    config_dir.mkdir(parents=True)
    binary_dir = tmp_path / "build" / "plugins"
    binary_dir.mkdir(parents=True)
    (binary_dir / "libserial_plugin.so").touch()
    (tmp_path / "plugins.conf").write_text("# Existing installation\n")
    source = config_dir / "serial.json"
    source.write_text('{"ports":[]}')

    update_plugin_configurations()
    installed = PluginsConfiguration.from_file().get_plugin("serial")
    assert installed is not None
    assert installed.enabled and installed.plugin_type == PluginType.NATIVE
    assert Path(installed.config_path).read_text() == source.read_text()
    assert installed.path == "./build/plugins/libserial_plugin.so"

    update_plugin_configurations()
    assert len(PluginsConfiguration.from_file().plugins) == 1
    source.unlink()
    update_plugin_configurations()
    disabled = PluginsConfiguration.from_file().get_plugin("serial")
    assert disabled is not None and not disabled.enabled
