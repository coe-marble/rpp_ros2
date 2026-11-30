"""Keep each manifest entry discoverable as one concrete plugin."""

import json
from pathlib import Path

import pytest

from rpp_plugin_registrator.library_manager import LibraryManager


LIBRARY_ROOT = Path(__file__).resolve().parents[1]
PLUGIN_ENTRIES = json.loads((LIBRARY_ROOT / "plugins.json").read_text())["Plugins"]


def test_registered_plugins_have_distinct_files():
    paths = [entry["Path"] for entry in PLUGIN_ENTRIES]
    assert len(paths) == len(set(paths))


@pytest.mark.parametrize("entry", PLUGIN_ENTRIES, ids=lambda entry: entry["Name"])
def test_manifest_selects_the_concrete_plugin(entry):
    # This discovery path only reads source files. Bypass manager initialization
    # so no registry is opened, changed, or required by the test.
    manager = LibraryManager.__new__(LibraryManager)
    plugin = manager._parse_plugin_info_from_file(
        LIBRARY_ROOT / entry["Path"],
        plugin_name=entry["Name"],
        declared_plugin_type=entry["PluginType"],
    )

    assert plugin.info["ClassName"] == entry["Name"]
    assert plugin.info["DeclaredPluginType"] == entry["PluginType"]
    assert [item["Name"] for item in plugin.info["ClassImplementations"]] == [entry["Name"]]
