"""Generate left assets in metres from the right hand. Run from any directory."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

ASSETS = Path(__file__).resolve().parent / "assets"
MODELS = ASSETS / "midas_description"
LEFT = ASSETS / "meshes_left"
TRI = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])


def reflect_stl(path):
    data = bytearray(path.read_bytes())
    count = int.from_bytes(data[80:84], "little")
    assert len(data) == 84 + 50 * count
    faces = np.frombuffer(data, TRI, offset=84)
    faces["normal"][:, 0] *= -1
    faces["v"][:, :, 0] *= -1
    faces["v"][:, [1, 2]] = faces["v"][:, [2, 1]]
    (LEFT / path.name).write_bytes(data)


def flip(node, key, indices):
    if key in node.attrib:
        values = node.get(key).split()
        for i in indices:
            values[i] = format(-float(values[i]), ".14g") if float(values[i]) else "0"
        node.set(key, " ".join(values))


def build():
    LEFT.mkdir(exist_ok=True)
    urdf = ET.parse(MODELS / "midas_hand_urdf.urdf")
    urdf.getroot().set("name", "midas_left_hand")
    # S = diag(-1,1,1). Positions use S, rotations S R S, hinge axes -S.
    for origin in urdf.iter("origin"):
        flip(origin, "xyz", [0])
        flip(origin, "rpy", [1, 2])
    for axis in urdf.iter("axis"):
        flip(axis, "xyz", [1, 2])
    for inertia in urdf.iter("inertia"):
        for key in ("ixy", "ixz"):
            flip(inertia, key, [0])
    for mesh in urdf.iter("mesh"):
        mesh.set("filename", "../meshes_left/" + Path(mesh.get("filename")).name)
    ET.indent(urdf, space="  ")
    urdf.write(MODELS / "midas_left_hand.urdf", encoding="utf-8", xml_declaration=True)

    mjcf = ET.parse(MODELS / "midas_whole_hand.xml")
    mjcf.getroot().set("model", "midas_left_hand")
    for node in mjcf.iter():
        if node.tag == "mesh":
            node.set("file", "../meshes_left/" + Path(node.get("file")).name)
        if node.tag in ("light", "camera"):
            continue  # preserve the viewing environment
        flip(node, "pos", [0])
        flip(node, "quat", [2, 3])
        flip(node, "axis", [1, 2])
        flip(node, "fullinertia", [3, 4])
    ET.indent(mjcf, space="  ")
    mjcf.write(MODELS / "midas_left_hand.xml", encoding="utf-8", xml_declaration=True)
    for path in (ASSETS / "meshes").glob("*.stl"):
        reflect_stl(path)


if __name__ == "__main__":
    build()
