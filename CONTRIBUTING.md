<!-- SPDX-License-Identifier: MPL-2.0 -->
# Contributing

## Set up

Use [uv](https://docs.astral.sh/uv/) from the repository root. Add
`--extra deme` on Linux with an NVIDIA driver for CUDA 12.8.

```sh
uv sync --python 3.12 --extra cpu
uv run --no-sync python -m unittest discover -s tests -v
```

## Verify

Test the built wheel, including the skill installation tests, not just
imports from the working directory:

```sh
uv build
uvx twine check --strict dist/*.whl dist/*.tar.gz
uv run --isolated --no-project --python 3.12 --with dist/*.whl python -m unittest discover -s tests -v
uv run --python 3.12 --extra cpu python -m unittest discover -s tests -v
uv run --no-sync python .github/test_release.py
```

The PyBullet tests skip in the base install. For dynamics changes, also run
the README examples on CUDA with `[deme]` and report scene and trace hashes,
parameters and versions.

## Rules

Do not commit generated results, private designs or data you cannot
redistribute. Contributions are MPL-2.0 except for the MIT skill under
`skills/bean-simulation`. Keep the upstream license notices.

## Commits

Use [Conventional Commits](https://www.conventionalcommits.org/): `feat:`,
`fix:`, `docs:`, and `!` with a `BREAKING CHANGE:` footer for breaking
changes. Release Please derives the changelog and version from them, so keep
a releasable `feat:`, `fix:` or breaking commit in the history that reaches
`main`. Maintainers follow [RELEASING](.github/RELEASING.md).
