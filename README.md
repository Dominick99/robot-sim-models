# robot-sim-models
Reusable robot models for simulations

## LEVI-A1 Fixed-Wing UAV (`models/levi-a1/`)

Self-contained fixed-wing UAV model ready to import into both **MuJoCo** and **JSBSim** (see [models/levi-a1/README.md](models/levi-a1/README.md) for specs and import snippets):

- `levi_a1.xml` — Reusable flyable MuJoCo model (`freejoint`, ellipsoid aerodynamic & collision primitives in `group="3"`, visual `.obj` meshes in `group="2"`, rear thrust + roll/pitch/yaw actuators, and IMU sensors).
- `scene.xml` — Open-field MuJoCo flight scene including `levi_a1.xml`, ground plane, skybox, tracking cameras, and a `cruise` keyframe.
- `launch_scene.xml` — Pneumatic catapult launch scene with a 16° rail, carbon bipod, sliding shuttle with wing-support arms, `catapult` pneumatic actuator, and `ready_on_rail` / `fire_catapult` keyframes.
- `airframe.xml` — Fixed-in-place airframe preview for inspecting the geometry from any angle.
- `jsbsim/` — Drop-in JSBSim root containing `aircraft/levi-a1/levi-a1.xml` and `fly.py`.
- `assets/` — Visual `.obj` meshes and textures exported from `levi_a1.blend` and `launcher.blend`.
- `scripts/build_airframe.py` & `scripts/build_launcher.py` — Parametric Blender 5.x scripts to regenerate the `.blend` files and all `.obj` meshes.

## JSBSim cruise demo

Start Docker Desktop in Linux container mode (or use Docker Engine with Compose),
then run this from the repository root:

```sh
docker compose run --build --rm jsbsim
```

The demo starts airborne and solves for the angle of attack, elevator command,
and throttle that balance forces and pitch moment near 16 m/s at 10 m altitude.
It holds those commands for 30 simulated seconds and prints flight telemetry
every five seconds. It exits with an error if trim fails or the aircraft leaves
the cruise envelope. The container installs all runtime dependencies.

The [JSBSim aircraft XML](models/levi-a1/jsbsim/aircraft/levi-a1/levi-a1.xml)
uses the MuJoCo model's mass, center of gravity, inertia, and thrust limit, plus
wing dimensions derived from the Blender generator. The aerodynamic
coefficients and linear throttle-to-thrust model are estimates for near-cruise
flight. The demo runs in the terminal and starts after launch.

## MuJoCo browser preview

Start Docker Desktop with Linux containers and run this from the repository root:

```sh
docker compose up --build
```

Open [the viewer](http://127.0.0.1:8080) and drag to orbit the airframe (`models/levi-a1/airframe.xml`).

To launch the pneumatic catapult scene (`launch_scene.xml`):

```sh
docker compose run --build --rm --service-ports viewer --model=models/levi-a1/launch_scene.xml
```

To launch the open-field flight scene (`scene.xml`) instead:

```sh
docker compose run --build --rm --service-ports viewer --model=models/levi-a1/scene.xml
```

Stop the viewer with Ctrl+C, or use `docker compose down` if it is running in the background.

To revisit the falling sphere, stop the airframe viewer first, then run:

```sh
docker compose run --build --rm --service-ports viewer --model=examples/drop.xml
```

## Regenerating meshes with Blender

```sh
blender --background --python models/levi-a1/scripts/build_airframe.py
```
