"""Generated worlds synced from another checkout still load: stale absolute model paths are relocated."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

from keybord_control.simulation import relocate_model_uris


def world_with(*uris: str) -> ET.ElementTree:
    xml = "<sdf><world name='w'>" + "".join(
        f"<model name='m{i}'><link name='l'><visual name='v'><geometry><mesh><uri>{u}</uri></mesh>"
        "</geometry></visual></link></model>" for i, u in enumerate(uris)) + "</world></sdf>"
    return ET.ElementTree(ET.fromstring(xml))


def test_paths_from_another_checkout_point_at_this_one(tmp_path: Path) -> None:
    # 2026-11-23 ThinkBook: runtime_project/world.sdf from the lab VM named /mnt/robotics/... and Vision
    # failed with "Failed to load a world".
    lamp = tmp_path / "models" / "props" / "lamp" / "lamp.gltf"
    lamp.parent.mkdir(parents=True)
    lamp.write_text("{}")
    tree = world_with("/mnt/robotics/Collaborative-UAV-Search-2/models/props/lamp/lamp.gltf",
                      "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Bed/1",
                      "/mnt/robotics/Collaborative-UAV-Search-2/models/props/missing/missing.gltf",
                      str(lamp))
    moved = relocate_model_uris(tree, tmp_path)
    uris = [u.text for u in tree.iter("uri")]
    assert moved == [("/mnt/robotics/Collaborative-UAV-Search-2/models/props/lamp/lamp.gltf", str(lamp))]
    assert uris[0] == str(lamp)
    assert uris[1].startswith("https://fuel")        # Fuel URIs untouched
    assert uris[2].startswith("/mnt/robotics")       # no local copy: left for Gazebo to report
    assert uris[3] == str(lamp)                      # already valid: untouched


def test_planner_provenance_ignores_where_the_models_live(tmp_path: Path) -> None:
    # The planner compares the archived launch copy with the source world; relocating model paths
    # must not make them "not match" (search_generated stopped with that warning on the ThinkBook).
    from mission_planner.inputs import environment_signature

    def write(name: str, root: str) -> Path:
        path = tmp_path / name
        path.write_text("<sdf><world name='w'><include><uri>" + root +
                        "/models/props/lamp/lamp.gltf</uri></include><model name='box'><pose>1 2 3 0 0 0</pose>"
                        "</model></world></sdf>")
        return path

    vm = write("vm.sdf", "/mnt/robotics/Collaborative-UAV-Search-2")
    here = write("here.sdf", "/home/someone/Robotics/Collaborative-UAV-Search-2")
    assert environment_signature(vm) == environment_signature(here)
    other = tmp_path / "other.sdf"
    other.write_text(here.read_text().replace("lamp/lamp.gltf", "vase/vase.gltf"))
    assert environment_signature(other) != environment_signature(here)
