"""Run as a script after building. No viewer or hardware needed."""
import numpy as np
import mujoco
from yourdfpy import URDF
from build_left import LEFT, MODELS

S = np.diag([-1., 1., 1.])
H = np.diag([-1., 1., 1., 1.])


def test_meshes():
    import xml.etree.ElementTree as ET
    import trimesh
    for path in LEFT.glob("*.stl"):
        mesh = trimesh.load_mesh(path, process=False)
        assert np.isfinite(mesh.vertices).all()
        assert 0.005 < mesh.extents.max() < .25
    assert len(list(LEFT.glob("*.stl"))) == 12
    urdf = ET.parse(MODELS / "midas_left_hand.urdf")
    mjcf = ET.parse(MODELS / "midas_left_hand.xml")
    for origin in urdf.findall(".//visual/origin"):
        assert origin.get("xyz") == "0 0 0"
    for geom in mjcf.iter("geom"):
        if geom.get("mesh"):
            assert geom.get("pos") == "0 0 0"
    # Inspect the end and side screw heads in Motor 3 coordinates (mm).
    v = trimesh.load_mesh(LEFT / "Palm_URDF.stl", process=False).vertices * 1000
    a = np.deg2rad(15)
    c, s = np.cos(a), np.sin(a)
    p = (v - [29.4473, 36.404, -10.5]) @ np.array([[-c,0,-s],[s,0,-c],[0,-1,0]])
    heads = [[15.5, y, -2.75] for y in (-13, -22.5)]
    heads += [[x, -31.5, z] for x in (-6.5, 6.5) for z in (-2.75, -8.25)]
    for point in heads:
        assert (np.linalg.norm(p - point, axis=1) < 2).sum() > 10
    # The opposite side must be clear of the old tab, clamp and screws.
    assert not np.any((p[:, 0] < -9.7) & (p[:, 0] > -16) &
                      (p[:, 1] > -25.4) & (p[:, 1] < -20.1) &
                      (p[:, 2] > -10.9) & (p[:, 2] < -.1))


def test_urdf():
    r = URDF.load(str(MODELS / "midas_hand_urdf.urdf"), load_meshes=False)
    l = URDF.load(str(MODELS / "midas_left_hand.urdf"))
    assert len(l.scene.geometry) == 20
    assert len(l.link_map) == 21
    assert l.base_link == r.base_link == "root"
    assert l.joint_names == r.joint_names and len(l.joint_names) == 20
    for name, link in l.link_map.items():
        ref = r.link_map[name].inertial
        if name == "root":
            continue
        assert link.inertial.mass == ref.mass
        np.testing.assert_allclose(link.inertial.inertia, S @ ref.inertia @ S)
        np.testing.assert_allclose(link.inertial.origin, H @ ref.origin @ H)
    for k in [0, .17, .45, .9]:
        q = {n:k*j.limit.upper + (1-k)*j.limit.lower for n,j in r.joint_map.items() if j.type == "revolute"}
        l.update_cfg(q)
        r.update_cfg(q)
        for n in r.link_map:
            np.testing.assert_allclose(l.get_transform(n), H @ r.get_transform(n) @ H, atol=1e-10)


def test_mjcf():
    models = [mujoco.MjModel.from_xml_path(str(MODELS / f)) for f in
              ("midas_whole_hand.xml", "midas_left_hand.xml")]
    right, left = models
    assert left.nu == 13 and left.neq == 3 and left.nq == 19
    a, b = (mujoco.MjData(m) for m in models)
    for k in range(1000):
        for m, d in zip(models, (a, b)):
            d.ctrl[:] = .12 * m.actuator_ctrlrange.sum(axis=1) * np.sin(k * .003)
            mujoco.mj_step(m, d)
        if k % 50 == 0 or k == 999:
            np.testing.assert_allclose(b.xpos, a.xpos @ S, atol=2e-7)
            np.testing.assert_allclose(b.site_xpos, a.site_xpos @ S, atol=2e-7)
            np.testing.assert_allclose(b.qpos, a.qpos, atol=2e-6)
            assert np.isfinite(b.qpos).all()
    assert abs(b.time - 1) < 1e-9
    print("End loop residuals (m)", np.linalg.norm(b.site_xpos[::2] - b.site_xpos[1::2], axis=1))


if __name__ == "__main__":
    test_meshes()
    test_urdf()
    test_mjcf()
    print("Left mesh, URDF and MJCF checks passed")
