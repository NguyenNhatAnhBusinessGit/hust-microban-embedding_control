"""Run locally. Only simulated time advances. No serial ports or network."""

from pathlib import Path

from microban_control import (
    IMU,
    STS3215,
    V1_LEFT_ANKLE,
    V1_RIGHT_KNEE,
    CommandRejected,
    DeviceGroup,
    Encoder,
    FaultCode,
    JointTrace,
    ServoBus,
    ServoConfig,
    SimTransport,
    record_run,
)


def main() -> None:
    sim = SimTransport()
    bus = ServoBus(sim)
    knee = STS3215(bus, ServoConfig(1, name="right-knee", profile=V1_RIGHT_KNEE), clock=sim.now)
    ankle = STS3215(
        bus, ServoConfig(2, direction=-1, name="left-ankle", profile=V1_LEFT_ANKLE), clock=sim.now
    )
    encoder = Encoder("knee-encoder", clock=sim.now)
    imu = IMU("pelvis-imu", clock=sim.now)
    rig = DeviceGroup("practice", knee, ankle, encoder, imu)

    step_s = 0.02
    trace = JointTrace(knee.name, source="simulation")
    rig.events.connect(trace.record)
    knee.target_reached.connect(
        lambda e: print(f"{e.time_s:.2f}s  Knee reached {e.target_deg:g} deg")
    )
    knee.rejected.connect(lambda e: print(f"Rejected {e.target_deg} deg: {e.reason}"))
    knee.sampled.when(
        lambda s: s.position_deg >= 15, lambda s: print(f"Crossed 15 deg at {s.time_s:.2f}s")
    )
    ankle.faulted.connect(
        lambda f: print(f"{f.device} fault: {f.code.value}"),
        where=lambda f: f.code == FaultCode.OVERLOAD,
    )
    ankle.recovered.connect(lambda f: print(f"{f.device} recovered: {f.code.value}"))

    print("OFFLINE", knee.limits, ankle.limits)
    with record_run(
        knee,
        ankle,
        encoder,
        imu,
        root=Path(__file__).resolve().parents[2] / "runs",
        label="Limits and overload recovery",
        step_s=step_s,
    ) as folder:
        knee.ping()
        ankle.ping()
        knee.poll()
        ankle.poll()
        try:
            knee.move_to_position(-10)
        except CommandRejected:
            pass
        knee.move_to_position(30)
        for step in range(1, 101):
            sim.advance(step_s)
            if step == 25:
                ankle.move_to_position(10)
            if step == 50:
                knee.move_to_position(5)
            # Synthetic fault, with recovery after five polls.
            sim.servos[2].status = 32 if 65 <= step < 70 else 0
            state = knee.poll()
            ankle.poll()
            # Illustrative samples from a mirrored encoder and stationary IMU.
            encoder.update(state.position_ticks)
            imu.update((0, 0, 9.80665), (0, 0, 0))
            rig.check_health()
        knee.stop()
        ankle.stop()
    trace.export(folder / "trial.json", joint=knee.profile.name, suggested_id=24, run=folder.name)
    trace.plot(folder / "position.svg")
    rig.close()
    for device in (knee, ankle, encoder, imu):
        device.close()
    print("Open", folder / "report.html")


if __name__ == "__main__":
    main()
