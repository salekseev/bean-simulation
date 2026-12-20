<!-- SPDX-License-Identifier: MPL-2.0 -->
# Contributing

Use uv from the repository root. Run the installed wheel, including the
skill installation tests, not just imports from the working directory:

```sh
uv build
uvx twine check --strict dist/*.whl dist/*.tar.gz
uv run --isolated --no-project --python 3.12 --with dist/*.whl python -m unittest discover -s tests -v
uv run --python 3.12 --extra cpu python -m unittest discover -s tests -v
```

The optional CPU control skips in the base install. For dynamics changes,
also run the README examples on CUDA with `[deme]`. Provide scene and trace
hashes, parameters and versions. Do not commit generated results, private
designs or data you cannot redistribute. Contributions are MPL-2.0 except
for the MIT skill. Keep the upstream license notices.

## Release

Before the first release, register a PyPI pending trusted publisher for
`bean-simulation`, owner `salekseev`, repository `bean-simulation`, workflow
`publish.yml`, environment `pypi`. Protect that GitHub environment with a
reviewer. Confirm package name availability and distribution rights.
After review and green CI, publish a GitHub release from main with tag
`v` followed by the exact project version. The release workflow builds and
tests the wheel, checks the version, then exchanges OIDC for upload access
in a separate job. No long-lived upload credential belongs in the repository.
