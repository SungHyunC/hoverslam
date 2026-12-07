# sim: vehicle simulator (Rust)

Status: placeholder. `hs-sim --help` shows the planned options. The simulator
will integrate the 6-DOF vehicle at 1 kHz (RK4), model the engine, gimbal,
mass depletion, wind, ground contact and sensors with seeded noise, and act as
the lockstep clock master for fsw (see `docs/icd.md`, section 6).
