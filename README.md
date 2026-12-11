# robot-sim-models
Reusable robot models for simulations

## Fixed-wing UAV (`models/fixed-wing/`)

Modeled in a MuJoCo Menagerie-style layout:

- `fixed_wing.xml` — Reusable flyable fixed-wing UAV (`freejoint`, ellipsoid aerodynamic & collision primitives in `group="3"`, visual `.obj` meshes in `group="2"`, rear thrust + roll/pitch/yaw actuators, and IMU sensors).
- `scene.xml` — Open-field flight scene including `fixed_wing.xml`, ground plane, skybox, tracking cameras, and a `cruise` keyframe.
- `launch_scene.xml` — Pneumatic catapult launch scene with a 16° rail, carbon bipod, sliding shuttle with wing-support arms, `catapult` pneumatic actuator, and `ready_on_rail` / `fire_catapult` keyframes.
- `airframe.xml` — Fixed-in-place airframe preview for inspecting the geometry from any angle.
- `assets/` — Visual `.obj` meshes exported from `fixed_wing.blend` and `launcher.blend`.
- `scripts/build_airframe.py` & `scripts/build_launcher.py` — Parametric Blender 5.x scripts to regenerate the `.blend` files and all `.obj` meshes.

## MuJoCo browser preview

Start Docker Desktop with Linux containers and run this from the repository root:

```sh
docker compose up --build
```

Open [the viewer](http://127.0.0.1:8080) and drag to orbit the airframe (`models/fixed-wing/airframe.xml`).

To launch the pneumatic catapult scene (`launch_scene.xml`):

```sh
docker compose run --build --rm --service-ports viewer --model=models/fixed-wing/launch_scene.xml
```

To launch the open-field flight scene (`scene.xml`) instead:

```sh
docker compose run --build --rm --service-ports viewer --model=models/fixed-wing/scene.xml
```

Stop the viewer with Ctrl+C, or use `docker compose down` if it is running in the background.

To revisit the falling sphere, stop the airframe viewer first, then run:

```sh
docker compose run --build --rm --service-ports viewer --model=examples/drop.xml
```

## Regenerating meshes with Blender

```sh
blender --background --python models/fixed-wing/scripts/build_airframe.py
```
