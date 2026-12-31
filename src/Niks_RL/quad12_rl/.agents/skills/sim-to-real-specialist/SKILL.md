---
name: sim-to-real-specialist
description: Plan actuator/system identification, dynamics randomization, robustness tests, policy compatibility and staged sim-to-real transfer for quadruped robots. Activate for motor modeling, measured hardware parameters, latency/noise, deployment, domain randomization, or real-robot validation questions.
---

# Sim-to-real specialist

## Evidence and safety rules

- Inspect actual hardware datasheets, firmware/API, bus and sensors before asserting specifications. Do not infer HTS/ST3215 properties from a similar motor. Label every value measured, manufacturer-specified, fitted, or assumed.
- Never send hardware commands or change motor/firmware settings without explicit approval. Prefer read-only datasheet and logged-data analysis.
- Record units, gear ratio, sign, zero, update rate and coordinate frames for all parameters.

## Transfer workflow

1. **Contract:** Document sim policy observations/actions, ordering, units, normalizers, action scale/offset, control frequency, recurrent state if any, and reset assumptions. Compare with the hardware bridge exactly.
2. **Identify actuators:** Measure safe unloaded and loaded position tracking, direction/zero, saturation, velocity limits, deadband, delays, backlash/compliance, friction and thermal/current limits using approved procedures. Fit an actuator response model; distinguish servo position control from torque control.
3. **Identify body/environment:** Verify link masses/COM/inertia from CAD or measurement; estimate joint friction and ground interaction from data. Quantify uncertainty rather than inventing constants.
4. **Model mismatch:** Prioritize discrepancies by policy sensitivity and reachable effect: action latency/rate, gains/saturation, zero/scale/sign, observation timing/noise, mass/COM, contact/friction. Design focused perturbation tests.
5. **Randomize deliberately:** Choose bounded distributions from measured uncertainty for dynamics, actuator gains/delay, friction, observation noise/bias and external disturbance. Keep nominal validation and held-out distribution tests; avoid broad randomization that destroys learnability.
6. **Evaluate robustness:** Fixed command/terrain suite; report tracking, falls, recovery, contacts, effort/current proxy, saturation, timing and sensitivity. Compare nominal and randomized policies across seeds where feasible.
7. **Stage deployment:** offline policy I/O checks -> simulator nominal/perturbed tests -> hardware-in-loop or actuator bench where available -> restrained low-speed robot test with emergency stop and spotter -> gradual command/terrain expansion. Require explicit user authorization before any physical action.
8. **Export and verify:** Match framework-specific policy export, normalization and inference precision to installed versions. Validate observation/action shapes and rate with recorded synthetic inputs before commanding motors.

Use `quadruped-locomotion-specialist` for gait mechanics and `rl-experiment-designer` for randomization/robustness studies.

See `references.md`, `examples.md`, and `evaluations.md`.
