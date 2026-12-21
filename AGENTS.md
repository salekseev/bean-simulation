<!-- SPDX-License-Identifier: MPL-2.0 -->
# Working on Bean Simulation

This file is for changing this repository. To use the library for a CAD
study, follow the [skill](skills/bean-simulation/SKILL.md) instead. Users
start from the [README](README.md); contributors from
[CONTRIBUTING](CONTRIBUTING.md).

## Layout

| Path | Responsibility |
|---|---|
| `src/bean_simulation/__init__.py` | Nominal bean (`OFFSETS`, `RADIUS`, `MASS`), seeded fill, disk crossings, clump shapes |
| `scene.py` | `Scene`: walls, sensors, checks, `beansim-1` archive |
| `cad.py` | Weld build123d tessellations into pivot-local meshes |
| `mesh.py` | Grooved and ellipsoid bean meshes with principal inertia |
| `measurements.py` | `Bean`, lot resampling and wall calibration from CSV |
| `flow.py`, `contacts.py` | Discharge summary, settling diagnostics, in-flight attribution, opposed loads, multi-bean bridges, pinch events |
| `engine.py` | Material constants and DEME helpers; takes a solver object |
| `dynamics.py` | DEME (single and batched) and XPBD pour loops; imports each solver inside its function |
| `study.py` | `Study`, backend choice, `run`, `run_batch`, `compare`, `beansim-study-1` report |
| `replay.py`, `templates/replay.html`, `usd.py`, `cli.py` | Replay HTML template, OpenUSD `.usda` export and the `bean-simulation` command |
| `xpbd.py`, `newton.py` | Optional Newton adapters; import `newton` and `warp` at module top |
| `skills/bean-simulation/` | MIT agent skill, packaged as `bean_simulation.skills` |
| `tests/` | `unittest` suite; runs in full with NumPy only (no CUDA required) |
| `examples/` | Illustrative scenes, studies and synthetic CSV fixtures |
| `.github/` | CI, release guard and [release process](.github/RELEASING.md) |

## Commands

Run from the repository root. Add `--extra deme` (and `--extra newton`) on Linux with CUDA.

```sh
uv sync --python 3.12
uv run --no-sync python -m unittest discover -s tests -v
uv run --no-sync python -m unittest discover -s tests -p test_flow.py -v
uv run --no-sync python examples/hopper.py && uv run --no-sync bean-simulation check hopper.npz --strict
uv run --no-sync python -c "import sys, bean_simulation.cli; assert not {'deme', 'newton', 'warp'} & set(sys.modules)"
uv run --no-sync bean-simulation doctor
```

Before finishing, run the full verify block in [CONTRIBUTING](CONTRIBUTING.md),
which tests the installed wheel. `uv sync` creates `uv.lock`; the project
does not track it.

## Rules

- Keep physical datums, proprietary meshes and acceptance criteria in
  consumers. Examples stay illustrative.
- Preserve the lightweight NumPy import. New solver imports must stay lazy,
  and core modules never import `xpbd` or `newton`.
- Use mm, g, seconds, +Z up and XYZW at the API. Name units in reports.
- Add a planted counterexample to new checks: a test that the check rejects
  a deliberately broken input.
- For solver changes compare the same starting poses, timestep and phase
  windows. Report skips, model limits and disagreement.
- Never change friction just to pass a control.
- Start new files with the SPDX header used by their neighbours. Preserve
  MPL-2.0 source headers and the MIT boundary under `skills/bean-simulation`.
- When CLI options, `Study` fields or CSV columns change, update the README
  and the skill references in the same change.

## Do not change without asking

- Saved formats: `beansim-1` scenes, `beansim-study-1` reports and the
  `result.json` keys that `replay` and `compare` read.
- `CHANGELOG.md`, `.github/.release-please-manifest.json` and the project
  version. Release Please owns them.
- `LICENSE`, `skills/bean-simulation/LICENSE`, the README provenance
  paragraph, `.github/chainguard/` and the publish workflow guards.
- The `package-data` globs in `pyproject.toml`, unless you also update the
  asset list in `tests/test_cli.py`.

## Commits

Use Conventional Commits. Removing or renaming public API is breaking: use
`!` and a `BREAKING CHANGE:` footer. Stage files by name, and do not commit
generated scenes, `runs/`, private designs or data you cannot redistribute.

## Done

1. The CONTRIBUTING verify block passes with no unexpected skips.
2. The lazy-import check above passes.
3. Docs match any changed behaviour.
4. The summary names every skipped solver run. DEME, Newton and XPBD need
   CUDA; without it, say which paths were not exercised.
