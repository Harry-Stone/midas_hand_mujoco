"""Generate left assets in metres from the right hand. Run from any directory."""
from pathlib import Path
import xml.etree.ElementTree as ET


ASSETS = Path(__file__).resolve().parent / "assets"
MODELS = ASSETS / "midas_description"
LEFT = ASSETS / "meshes_left"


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
    for origin in urdf.findall(".//visual/origin"):
        origin.set("xyz", "0 0 0")
    urdf.getroot().insert(0, ET.Comment(" Horns-out CAD with four end and two side screws on Motor 3. Angles use logical joint coordinates. "))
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
    for geom in mjcf.iter("geom"):
        if geom.get("mesh"):
            geom.set("pos", "0 0 0")
    mjcf.getroot().insert(0, ET.Comment(" Horns-out CAD with four end and two side screws on Motor 3. Contact proxies retain the original dimensions. "))
    ET.indent(mjcf, space="  ")
    mjcf.write(MODELS / "midas_left_hand.xml", encoding="utf-8", xml_declaration=True)



if __name__ == "__main__":
    import argparse
    import sys

    parser = argparse.ArgumentParser()
    parser.add_argument("--cad", type=Path, help="Also regenerate visuals from the matching CAD checkout")
    args = parser.parse_args()
    build()
    if args.cad:
        sys.path.insert(0, str(args.cad.resolve()))
        from cad_meshes import load_world, visuals
        visuals(load_world(args.cad / "MIDAS_Left.step"), MODELS / "midas_left_hand.xml", LEFT)
