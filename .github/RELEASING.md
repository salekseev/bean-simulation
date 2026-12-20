<!-- SPDX-License-Identifier: MPL-2.0 -->
# Releasing

Releases are automated from Conventional Commits on `main`. Do not manually
tag, edit the manifest or bump the package version.

## One-time setup

1. Give [Octo-STS](https://github.com/apps/octo-sts) access to this repository.
   The [trust policy](chainguard/release-please.sts.yaml) matches the
   repository's immutable GitHub subject and the release workflow on `main`.
   Check the subject again after a rename or transfer. Forks need their own
   policy, workflow guards and publisher. Never paste an installation token.
2. Confirm the [pypi environment](https://github.com/salekseev/bean-simulation/settings/environments)
   permits only `v*` tags and requires owner review. These are GitHub settings,
   not properties of a checkout.
3. Configure the [PyPI trusted publisher](https://pypi.org/manage/project/bean-simulation/settings/publishing/)
   with GitHub owner `salekseev`, repository `bean-simulation`, workflow
   **`publish.yml`** and environment **`pypi`**. No PyPI token is needed.

## Each release

1. On a push to `main`, [Release Please](workflows/release-please.yaml)
   exchanges GitHub OIDC for a short-lived Octo-STS GitHub App token and
   updates a release PR with the changelog, manifest and Python version.
   Check CI and the diff, especially the version. Merge the release PR when
   ready. The next run creates the tag and GitHub release. The App token
   lets the release event start another workflow.
2. [Publish](workflows/publish.yml) checks that the tagged commit belongs to
   `main` and its stable tag, manifest, project and wheel versions agree.
   The read-only build job builds the sdist and wheel with uv, checks them
   with Twine and runs the installed tests.
3. Review the tag and artifacts before approving the `pypi` deployment.
   Only this job gets the publishing OIDC permission. It downloads the tested
   files without checking out or running project code. Verify the release on
   [PyPI](https://pypi.org/project/bean-simulation/) with
   `uvx --from 'bean-simulation==X.Y.Z' bean-simulation doctor`.

For a failed token exchange, check the App installation, policy and workflow
identity, then manually run Release Please on `main`. If publishing fails,
check PyPI for partial uploads before retrying the failed job. Published
files cannot be replaced. Never move a released tag to change its contents.
