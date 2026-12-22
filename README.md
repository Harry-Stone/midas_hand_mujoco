## MIDAS Hand MuJoCo

This repo contains the MuJoCo-only MIDAS whole-hand simulation.

Primary assets:

- `assets/midas_description/midas_whole_hand.xml`
- `assets/midas_description/midas_hand_urdf.urdf`
- `assets/meshes/*.stl`
- `assets/simulate_whole_hand.py`

Run the interactive viewer:

```bash
python assets/simulate_whole_hand.py
```

Run a headless smoke test:

```bash
python assets/simulate_whole_hand.py --no-viewer --steps 1000
```

The three non-thumb fingers use MJCF `equality/connect` constraints to close
the PIP-DIP linkage loops. No lookup table is used in this MuJoCo model.

## Left hand

Open [the left URDF](assets/midas_description/midas_left_hand.urdf) with
a loader that resolves relative paths, or load
[the left MJCF](assets/midas_description/midas_left_hand.xml) in MuJoCo.
Keep the adjacent `assets/meshes_left` directory with both files. The meshes
are simplified simulation visuals in metres. Use the separate mechanical
STEP and millimetre STLs for fabrication.

The left model reflects X in both the root frame and every local frame.
Joint names, coordinate signs, limits and actuator order match the original.
Use separate namespaces when loading two hands. With S = diag(-1, 1, 1),
translations use S, revolute axes use −S, and rotations and inertia tensors
use S R S and S I S. The fixed-base horns-out visuals come from
[the matching CAD](https://github.com/Harry-Stone/midas_hand_cad/tree/horns-out-fixed-thumb).
They show the actual motor orientations and wrist hardware. The six-screw
Motor 3 mount uses the first cable-fix palm plate with four end screws and
two side screws. There is no clamp. The display meshes are decimated in each link frame.
Masses, reflected inertias and simple contact shapes remain estimates.
Motor 3 retains the wrist-facing horn and the left encoder sign of −1.
The nominal mirrored thumb flexion axes differ from the STEP shaft lines
by 0.13 mm. The CAD motion check accounts for that difference.

**Do not drive to the nominal endpoints on hardware.** The CAD sweep found
thumb bracket contact with the palm near 2.06 rad of roll, plus interference
in some thumb, finger spread and fist poses. Check the
[mechanical results](https://github.com/Harry-Stone/midas_hand_cad/blob/horns-out-fixed-thumb/README.md#motion-check)
and verify a smaller working range on your assembly. The left API converts
the eight rotated and five retained motor directions at the hardware boundary.

The URDF retains the original fixed root and 19 revolute joints. Its
tree cannot enforce the three finger linkage loops. Use MJCF for those
constraints and 13 actuators. URDF zero effort and velocity entries are
upstream placeholders. Do not use the models as hardware calibration or
send joint values directly to a left-hand servo.

### Regeneration and checks

From this checkout, create a workspace environment if needed.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install numpy yourdfpy==0.0.60 mujoco==3.16.0
.venv/bin/python build_left.py
.venv/bin/python test_left.py
```

The default build reuses the committed meshes. To regenerate them, pull
LFS in the matching sibling CAD checkout, then run the following here.

```bash
.venv/bin/python -m pip install -r ../midas_hand_cad/requirements.txt
.venv/bin/python build_left.py --cad ../midas_hand_cad
.venv/bin/python test_left.py
```

The test checks the six screw locations, clamp removal, four URDF poses,
inertial data, and mirrored body and linkage-site positions during 1,000
headless steps. These scripts run directly without ROS. For a colcon
workspace, expose the virtual environment after sourcing ROS and the overlay.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/.venv/lib/python3.12/site-packages:$PYTHONPATH"
```
