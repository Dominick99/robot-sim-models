# robot-sim-models
Reusable robot models for simulations

## MuJoCo browser preview

Start Docker Desktop with Linux containers and run this from the repository root:

```sh
docker compose up --build
```

Open [the viewer](http://127.0.0.1:8080). Press **Reset** to drop the orange
sphere onto the floor again. Drag the view to orbit the scene. Stop the viewer
with Ctrl+C in the terminal.

The container installs MuJoCo Studio and runs the physics. Your browser renders
the scene. `examples/drop.xml` describes the floor, sphere, and the free joint
that lets the sphere fall under gravity.
