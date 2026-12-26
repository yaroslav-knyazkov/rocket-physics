"""Demo: the same made-up rocket flown as a planar 3DOF (one vertical plane), then as a point mass.

    python examples/demo_planar.py

Planar 3DOF keeps the rocket's rotation (pitch, weathercocking, angle of attack) but locks the
motion into the vertical plane of the rail, so nothing goes sideways. It is the 6DOF model with
a plane lock (`dynamics = "planar"`), so it needs the same rigid-body inputs as 6DOF.

Every physical number lives in `demo_6dof.toml` and is a PLACEHOLDER: replace it with your rocket's
data. The demo only changes the `dynamics` key.
"""

from __future__ import annotations

import sys
import tempfile
import tomllib
from pathlib import Path

import rocket_physics.api as api
from rocket_physics.presentation import FlightInfo, write_flight_csv

SCENARIO = Path(__file__).with_name("demo_6dof.toml")


def main(duration: float = 120.0, csv_dir: Path | None = None) -> dict[str, float]:
    """Fly planar and point-mass, print both, return the two apogees (m above the pad)."""
    base = tomllib.loads(SCENARIO.read_text(encoding="utf-8"))
    base["integration"]["duration"] = duration

    apogees = {}
    for model in ("planar", "point"):
        scenario = {**base, "dynamics": model}
        result = api.run_simulation("flight", scenario)
        print(f"\n===== dynamics = {model!r} =====")
        FlightInfo(result).info_all()
        apogees[model] = float(result.apogee_agl[0])
        if csv_dir is not None:
            write_flight_csv(result, Path(csv_dir) / f"flight_{model}.csv")

    print(
        f"\napogee above the pad: planar {apogees['planar']:.1f} m, point mass "
        f"{apogees['point']:.1f} m (the difference: planar drops the wind across its plane, and "
        f"the point mass is an instant weathercock that turns the thrust with the air at once, "
        f"while the rigid body needs time to turn)"
    )
    return apogees


if __name__ == "__main__":
    out = Path(tempfile.mkdtemp(prefix="rocket_demo_planar_"))
    main(*(float(a) for a in sys.argv[1:2]), csv_dir=out)
    print(f"CSV written to {out}")
