<!-- SPDX-License-Identifier: MPL-2.0 -->
# Working on Bean Simulation

Use the [skill](skills/bean-simulation/SKILL.md) for CAD studies.
Keep physical datums, proprietary meshes and acceptance criteria in consumers.
Preserve the lightweight NumPy import. New solver imports must stay lazy.
Use mm, g, seconds, +Z up and XYZW at the API. Name units in reports.

Test installed artifacts using [CONTRIBUTING](CONTRIBUTING.md). Add a planted
counterexample to new checks. For solver changes compare the same starting
poses, timestep and phase windows. Report skips, model limits and disagreement.
Never change friction just to pass a control. Preserve MPL-2.0 source headers
and the MIT boundary under `skills/bean-simulation`.
