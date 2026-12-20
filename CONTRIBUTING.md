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

Use Conventional Commits (`feat:`, `fix:`, `docs:` and `!` for breaking
changes). Keep a releasable `feat:` or `fix:` in the history that reaches
`main`. Do not manually tag, edit the manifest or bump the package version.

### One-time setup

1. Give [Octo-STS](https://github.com/apps/octo-sts) access to this repository.
   The [trust policy](.github/chainguard/release-please.sts.yaml) matches the
   repository's immutable GitHub subject and the release workflow on `main`.
   Check the subject again after a rename or transfer. Forks need their own
   policy, workflow guards and publisher. Never paste an installation token.
2. Confirm the [pypi environment](https://github.com/salekseev/bean-simulation/settings/environments)
   permits only `v*` tags and requires owner review. These are GitHub settings,
   not properties of a checkout.
3. Register a [pending PyPI trusted publisher](https://pypi.org/manage/account/publishing/)
   before the first release. Use project `bean-simulation`, GitHub owner
   `salekseev`, repository `bean-simulation`, workflow **`publish.yml`**,
   environment **`pypi`**. For an existing project, configure that publisher
   in the project's publishing settings instead. No PyPI token is needed.

### Each release

1. On a push to `main`, [Release Please](.github/workflows/release-please.yaml)
   exchanges GitHub OIDC for a short-lived Octo-STS GitHub App token and
   updates a release PR with the changelog, manifest and Python version.
   The initial `0.0.0` manifest means unreleased; expect `v0.1.0` first.
   Check CI and the diff, especially the first version. Merge the release
   PR when ready. The next run creates the tag and GitHub release. The App
   token lets the release event start another workflow.
2. [Publish](.github/workflows/publish.yml) checks that the tagged commit
   belongs to `main` and its stable tag, manifest, project and wheel versions
   agree. The read-only build job builds the sdist and wheel with uv, checks
   them with Twine and runs the installed tests.
3. Review the tag and artifacts before approving the `pypi` deployment.
   Only this job gets the publishing OIDC permission. It downloads the tested
   files without checking out or running project code. Verify the release on
   [PyPI](https://pypi.org/project/bean-simulation/) with
   `uvx --from 'bean-simulation==0.1.0' bean-simulation doctor` (use the actual version).

For a failed token exchange, check the App installation, policy and workflow
identity, then manually run Release Please on `main`. If publishing fails,
check PyPI for partial uploads before retrying the failed job. Published
files cannot be replaced. Never move a released tag to change its contents.
