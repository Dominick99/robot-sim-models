"""Trim the LEVI-A1 fixed-wing UAV and demonstrate open-loop cruise in JSBSim."""

from pathlib import Path

import jsbsim
import numpy as np


METERS_PER_FOOT = 0.3048
CRUISE_SPEED = 16.0
CRUISE_ALTITUDE = 10.0
STEP = 0.005
DURATION = 30
ELEVATOR = "fcs/elevator-cmd-norm"
THROTTLE = "uav/throttle"
ACCELERATIONS = (
    "accelerations/udot-ft_sec2",
    "accelerations/wdot-ft_sec2",
    "accelerations/qdot-rad_sec2",
)


def initialize(sim, controls):
    alpha, elevator, throttle = controls
    sim["ic/h-sl-ft"] = CRUISE_ALTITUDE / METERS_PER_FOOT
    sim["ic/vt-fps"] = CRUISE_SPEED / METERS_PER_FOOT
    sim["ic/alpha-deg"] = alpha
    sim["ic/gamma-deg"] = 0.0
    sim[ELEVATOR] = elevator
    sim[THROTTLE] = throttle
    if not sim.run_ic():
        raise RuntimeError("JSBSim could not initialize cruise")
    return np.array([sim.get_property_value(name) for name in ACCELERATIONS])


def trim(sim):
    # Solve longitudinal force and pitch-moment balance at zero flight-path angle.
    controls = np.array([7.0, 0.1, 0.15])
    increments = np.diag([0.01, 0.001, 0.001])
    for _ in range(12):
        residual = initialize(sim, controls)
        if np.linalg.norm(residual, ord=np.inf) < 1e-7:
            alpha, elevator, throttle = controls
            if not (-1 <= elevator <= 1 and 0 <= throttle <= 1):
                raise RuntimeError("Cruise trim exceeds the available controls")
            return alpha, elevator, throttle
        jacobian = np.column_stack([
            (initialize(sim, controls + delta) - residual) / step
            for delta, step in zip(increments, increments.diagonal())
        ])
        controls -= np.linalg.solve(jacobian, residual)
    raise RuntimeError("Could not trim the UAV at 16 m/s")


def main():
    model_root = Path(__file__).resolve().parent
    sim = jsbsim.FGFDMExec(str(model_root))
    sim.set_debug_level(0)
    if not sim.load_model("levi-a1"):
        raise RuntimeError("JSBSim could not load the LEVI-A1 model")
    sim.set_dt(STEP)
    alpha, elevator, throttle = trim(sim)
    print(f"Trim  alpha {alpha:.2f}°  elevator {elevator:+.3f}  throttle {throttle:.1%}")
    print(" time (s)   speed (m/s)   altitude (m)   roll (deg)   pitch (deg)")

    # Hold the trim commands throughout the demo so drift stays visible.
    steps = round(DURATION / STEP)
    report_interval = round(5 / STEP)
    for index in range(steps + 1):
        speed = sim["velocities/vtrue-fps"] * METERS_PER_FOOT
        altitude = sim["position/h-sl-ft"] * METERS_PER_FOOT
        roll = sim["attitude/phi-deg"]
        pitch = sim["attitude/theta-deg"]
        if index % report_interval == 0:
            print(f"{sim.get_sim_time():9.1f} {speed:13.2f} {altitude:14.2f} {roll:12.2f} {pitch:13.2f}")
        if not (
            abs(speed - CRUISE_SPEED) < 0.5
            and abs(altitude - CRUISE_ALTITUDE) < 1
            and abs(roll) < 2
        ):
            raise RuntimeError("Flight diverged from the cruise envelope")
        if index < steps and not sim.run():
            raise RuntimeError("JSBSim ended before completing the flight")


if __name__ == "__main__":
    main()
