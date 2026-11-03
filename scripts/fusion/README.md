# Run 25 raw-log replay

`L09_E023_raw_excerpt.csv` and `L09_E016_raw_excerpt.csv` retain the original
telemetry columns and timestamps from `fish_log_20261020_180826.csv`. Only the
rows around the two drives and the columns needed for the calculation are included.

1. Install NumPy, pandas and SciPy in a Python environment.
2. Run `python rebuild_fusion_fixture.py`.
3. Run `python verify_fusion_replay.py --fixture rebuilt_fusion_fixture.json`.
4. Optionally add `--candidate my_output.csv` to compare another implementation.

To read the complete original instead of the included excerpts, run
`python rebuild_fusion_fixture.py --raw-csv <path-to-original-log>`.

The rebuild calculates native pressure packets and D0, obtains the frequency
seed and refinement from MPU_GY, obtains yaw rate amplitude and phase from GY,
and integrates the MPU9250 with logged EKF attitude. The reconstructed fixture
includes the fitted yaw parameters and phase at each pressure packet.

Fixed replay metadata includes the two drive bounds, selected pressure branch,
air-offset calibration from the full source epoch, CAD geometry, alignment
from a separate towing run and pressure coefficients fit with 10/20 excluded.
Expected evaluation times and outputs are carried over for comparison. The
frequency/phase fit and the centered lever-arm filter are offline calculations.
