"""Run as a script after building. No viewer or hardware needed."""
import numpy as np
import mujoco
from yourdfpy import URDF
from build_left import ASSETS, LEFT, MODELS, TRI

S = np.diag([-1., 1., 1.])
H = np.diag([-1., 1., 1., 1.])


def test_meshes():
    for src in (ASSETS / "meshes").glob("*.stl"):
        f = np.fromfile(src, TRI, offset=84)
        g = np.fromfile(LEFT / src.name, TRI, offset=84)
        assert np.array_equal(f["v"] @ S, g["v"][:, [0, 2, 1]])
        assert np.array_equal(f["normal"] @ S, g["normal"])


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
