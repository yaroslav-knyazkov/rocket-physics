"""Demo: the made-up rocket flown as a full 6DOF rigid body with a crosswind.

    python examples/demo_6dof.py

6DOF integrates position, velocity, mass, attitude (quaternion) and body rates: the rocket can
roll, yaw and drift out of the launch plane. The demo flies it with a wind that blows across the
rail azimuth, so the sideways drift and the angle of attack show up in the printed summary; the
same flight as a planar run stays in its plane.

Every physical number lives in `demo_6dof.toml` and is a PLACEHOLDER: replace it with your rocket's
data (inertia, damping derivatives c_mq and c_lp, propellant inertia, drag table). The wind below
is a placeholder as well. Under a parachute the rocket is a point mass (attitude frozen).
"""

from __future__ import annotations

import sys
import tempfile
import tomllib
from pathlib import Path

import rocket_physics.api as api
from rocket_physics.presentation import FlightInfo, write_flight_csv

SCENARIO = Path(__file__).with_name("demo_6dof.toml")

# PLACEHOLDER: replace with your site's wind. Blows FROM 0 deg (North): across a rail at 270 deg.
CROSSWIND = {"name": "uniform", "params": {"speed_m_s": 6.0, "direction_from_deg": 0.0}}


def main(duration: float = 120.0, csv_dir: Path | None = None) -> float:
    """Fly 6DOF, print the summary, optionally write the CSV; return the apogee."""
    scenario = tomllib.loads(SCENARIO.read_text(encoding="utf-8"))
    scenario["dynamics"] = "6dof"
    scenario["environment"]["wind"] = CROSSWIND
    scenario["integration"]["duration"] = duration

    result = api.run_simulation("flight", scenario)
    FlightInfo(result).info_all()
    if csv_dir is not None:
        write_flight_csv(result, Path(csv_dir) / "flight_6dof.csv")
    return float(result.apogee_agl[0])


if __name__ == "__main__":
    out = Path(tempfile.mkdtemp(prefix="rocket_demo_6dof_"))
    main(*(float(a) for a in sys.argv[1:2]), csv_dir=out)
    print(f"CSV written to {out}")
