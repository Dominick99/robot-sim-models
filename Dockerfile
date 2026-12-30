FROM python:3.12-slim AS jsbsim

WORKDIR /sim
RUN python -m pip install --no-cache-dir --only-binary=:all: "jsbsim==1.3.3" "numpy==2.4.6"
COPY models/levi-a1/jsbsim/ .
ENTRYPOINT ["python", "fly.py"]

FROM python:3.12-slim AS viewer

WORKDIR /preview
RUN python -m pip install --no-cache-dir --only-binary=:all: "mujoco-studio==4.0.1"
COPY examples/drop.xml examples/drop.xml
COPY models/levi-a1/*.xml models/levi-a1/
COPY models/levi-a1/assets/ models/levi-a1/assets/

ENTRYPOINT ["python", "-m", "mujoco.studio.viewer", "--gfx=web", "--port=8080"]
CMD ["--model=models/levi-a1/airframe.xml"]
