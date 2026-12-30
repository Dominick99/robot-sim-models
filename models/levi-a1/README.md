# LEVI-A1 Fixed-Wing UAV

Reusable fixed-wing pusher UAV model packaged for both **MuJoCo** and **JSBSim**.

## Specifications

| Parameter | Value |
| --- | --- |
| Wingspan | 1.64 m |
| Length | 1.28 m |
| Reference wing area | 0.2952 m² |
| Mean aerodynamic chord | 0.1904 m |
| Mass | 2.2 kg |
| Inertia (`Ixx`, `Iyy`, `Izz`) | `0.18`, `0.14`, `0.30` kg·m² |
| Propulsion | Rear pusher, ~10" wooden propeller (25 N max thrust) |
| Nominal cruise | 16 m/s at 10 m altitude |

## Importing into MuJoCo

Include `levi_a1.xml` in your own MJCF scene (keeping `assets/` alongside it):

```xml
<mujoco model="my_scene">
  <include file="path/to/models/levi-a1/levi_a1.xml"/>
</mujoco>
```

Or load one of the bundled scenes directly in Python:

```python
import mujoco

model = mujoco.MjModel.from_xml_path("models/levi-a1/scene.xml")
data = mujoco.MjData(model)
```

Available MJCF files:
- `levi_a1.xml` — Standalone flyable UAV (`freejoint`, actuators: `thrust`, `roll`, `pitch`, `yaw`, IMU sensors).
- `scene.xml` — Open-field cruise scene (`cruise` keyframe).
- `launch_scene.xml` — 16° pneumatic catapult launcher (`ready_on_rail` and `fire_catapult` keyframes).
- `airframe.xml` — Fixed-in-place model for visual inspection.

## Importing into JSBSim

Point JSBSim at `models/levi-a1/jsbsim` as the root directory (or copy `jsbsim/aircraft/levi-a1/` into your own JSBSim `aircraft/` directory):

```python
import jsbsim

sim = jsbsim.FGFDMExec("models/levi-a1/jsbsim")
sim.load_model("levi-a1")
```

Run the included cruise trim example:

```sh
python models/levi-a1/jsbsim/fly.py
```

Or via Docker from the repository root:

```sh
docker compose run --build --rm jsbsim
```
