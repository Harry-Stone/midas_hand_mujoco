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
use S R S and S I S. Mesh winding is reversed. The inertias and visuals
approximate a mirrored right hand, including its electronics. The revised
palm cable routing and the real board mass distribution are omitted.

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

The test checks every triangle, link transforms at four configurations,
inertial data, and mirrored body and linkage-site positions during 1,000
headless steps. These scripts run directly without ROS. For a colcon
workspace, expose the virtual environment after sourcing ROS and the overlay.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/.venv/lib/python3.12/site-packages:$PYTHONPATH"
```
