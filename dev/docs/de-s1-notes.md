# DE-S1 notes: sensor specs and error models

- `config/avionics.py`: `InertialSensorSpec`, `BarometerSpec`, `GpsSpec`, `MagnetometerSpec`, `ImuSpec`, `BodyPoint`, `PortErrorTable`, `MagneticField`, `AvionicsSpec` (sensors only; `[avionics.ekf]`, `pad_*`, liftoff keys are DE-E4/E-loop). Unit helpers `micro_g_per_root_hz`, `deg_per_s_per_root_hz`.
- `noise_enabled = false` on a spec makes that sensor ideal (reading = truth, no draws); a zero error term is off.
- Models: `InertialSensor`, `Barometer` (ISA by default via `measure_at_altitude`), `Gps` (returns `GpsFix`; NaN when invalid; draws every call), `Magnetometer`. Each takes its `sensor_rng(seed, name)` stream (names per spec §7.7).
- Callers pass `dt` (default: sample period). Lever arm for IMU/antenna: `BodyPoint.from_cg(x_cg_station)`.
- Latency is only the spec field; the task layer (DE-E4) delays the fix.
- Not done by choice: `declination_std_deg` is carried in the spec for the estimator, the truth uses the exact declination. Misalignment terms are independent per off-diagonal element (not skew-symmetric).
- LaTeX: `dev/docs/latex-pending/de-s1.tex`; labels in `PENDING_DOC_LABELS` under `# DE-S1`.
