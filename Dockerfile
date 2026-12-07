FROM python:3.12-slim

WORKDIR /preview
RUN python -m pip install --no-cache-dir --only-binary=:all: "mujoco-studio==4.0.1"
COPY examples/drop.xml examples/drop.xml

CMD ["python", "-m", "mujoco.studio.viewer", "--gfx=web", "--port=8080", "--model=examples/drop.xml"]
