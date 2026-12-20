<!-- SPDX-License-Identifier: MIT -->
# Matched studies

From the Bean Simulation checkout, use `uv sync --python 3.12 --extra deme --extra cpu`
on Linux with a CUDA 12.8 capable driver, or omit `--extra deme` for static
CPU pours. In a consumer project use its locked dependencies instead.
NumPy alone supports checking, report
comparison and replay. `doctor` detects availability, not numerical health.

Use a JSON study, for example
`{"count":12,"settle_ms":100,"drive_ms":300,"hold_ms":200,"motion":{"wheel":{"rpm":20}}}`.
An empty motion map is a gravity pour. A wall can instead take
`{"hz":100,"amplitude_mm":[0,-0.1,0.1]}` for whole cycles of prescribed
translation. Both commands are estimates until measured.

```sh
uv run --no-sync bean-simulation run base.npz --study study.json --backend deme --seeds 8 9 --out runs/base
uv run --no-sync bean-simulation run next.npz --study study.json --backend deme --seeds 8 9 --out runs/next
uv run --no-sync bean-simulation compare runs/base/8 runs/next/8
uv run --no-sync bean-simulation replay runs/next/8
```

Read `result.json` rather than parsing solver logs. Compare each seed
separately; keep the starting poses, sensors, solver and all non-design
parameters fixed. A repeated seed fixes placement, not GPU ordering. Repeat
questionable DEME runs at 25 and 12.5 microseconds (`dt` in seconds).
Never rank designs from runs flagged `settling_suspect`.
