"""Build the combined URDF and the locally served Three.js preview."""
import json
import xml.etree.ElementTree as ET
from importlib.resources import files
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "preview"


def pose(origin):
    matrix = trimesh.transformations.euler_matrix(*map(float, origin.get("rpy", "0 0 0").split()))
    matrix[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
    return matrix


def build():
    robot = ET.parse(ROOT / "urdf/sunday.urdf")
    scene = trimesh.Scene(base_frame="world")
    scene.graph.update(frame_to="base_link", frame_from="world")
    for joint in robot.findall("joint"):
        scene.graph.update(frame_to=joint.find("child").get("link"),
                           frame_from=joint.find("parent").get("link"),
                           matrix=pose(joint.find("origin")))
    for link in robot.findall("link"):
        name = link.get("name")
        visual = link.find("visual")
        mesh = trimesh.load_mesh((ROOT / "urdf") / visual.find("geometry/mesh").get("filename"))
        color = np.fromstring(visual.find("material/color").get("rgba"), sep=" ")
        mesh.visual.vertex_colors = np.rint(color * 255).astype(np.uint8)
        scene.add_geometry(mesh, parent_node_name=name, node_name=name + "_mesh",
                           geom_name=name, transform=pose(visual.find("origin")))
    OUT.mkdir(exist_ok=True)
    joints = []
    for joint in robot.findall("joint"):
        if joint.get("type") == "fixed":
            continue
        limit = joint.find("limit")
        joints.append(dict(name=joint.get("name"), type=joint.get("type"),
                           child=joint.find("child").get("link"),
                           axis=list(map(float, joint.find("axis").get("xyz").split())),
                           lower=float(limit.get("lower")), upper=float(limit.get("upper"))))
    (OUT / "joints.json").write_text(json.dumps(joints, indent=2))
    (OUT / "robot.glb").write_bytes(scene.export(file_type="glb"))
    resource = files("trimesh").joinpath("resources/templates/viewer.zip")
    with ZipFile(resource) as archive:
        template = archive.read("viewer.html.template").decode()
    # Use the bundled, version-locked Three.js library, controls and GLTF loader.
    library, separator, _ = template.split("<script>", 1)[1].partition("var camera,controls,scene,renderer,tracklight;")
    if not separator:
        raise ValueError("Unexpected trimesh viewer template")
    (OUT / "three-viewer.js").write_text(library)


if __name__ == "__main__":
    build()
