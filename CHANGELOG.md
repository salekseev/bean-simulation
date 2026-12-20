# Changelog

## [0.2.0](https://github.com/salekseev/bean-simulation/compare/v0.1.0...v0.2.0) (2026-12-20)


### ⚠ BREAKING CHANGES

* removed bean_simulation.inertia_x, bean_simulation.engine.add_mesh_grain, engine.add_mesh_grains, engine.contact_pairs, bean_simulation.xpbd.add_clumps and xpbd.material.

### Documentation

* expand AGENTS.md into the agent development guide and import it from CLAUDE.md ([6089ed0](https://github.com/salekseev/bean-simulation/commit/6089ed05b41aec5514350d3b0e03b61dce3266edc50f693fe2f3f397e34acff4))
* install the skill's tooling from PyPI first ([61ae298](https://github.com/salekseev/bean-simulation/commit/61ae298d6f67061c49612c9b24a1b705492f18f113167c0139777fbd799a8fa8))
* move the maintainer release runbook to .github/RELEASING.md ([8c2dcf8](https://github.com/salekseev/bean-simulation/commit/8c2dcf82e23ec7eb2abb69603d8419e7b2360f87e388f892e34ca557ecd76731))
* rewrite the README around PyPI installs and a quickstart ([584dcc8](https://github.com/salekseev/bean-simulation/commit/584dcc8e824e5b8f85ee4e2af9d03bec3b7f0263d168adbb4c20c7515b43ad81))
* say how the study commands change with an installed tool ([ee3e53a](https://github.com/salekseev/bean-simulation/commit/ee3e53a4e4f13a73061e0e4a67a08ddb9bdf3b71ba7c8e9204ce57e020ec2dcf))


### Code Refactoring

* remove unreferenced mesh-grain, contact-pair and XPBD clump helpers ([65a670b](https://github.com/salekseev/bean-simulation/commit/65a670b7026d4ee48e57a2439160f021fd89e55c6f24af2f87e70768878fb196))

## 0.1.0 (2026-12-20)


### Features

* add a lean xpbd extra without MuJoCo and report solver capabilities ([df1f5bc](https://github.com/salekseev/bean-simulation/commit/df1f5bca5ce2256265f87bec069d6b9219a85dbf9cab07ce6be96be56cbff608))
* sample paired bean measurements and calibrate sliding and rebound from bench trials ([5018ba0](https://github.com/salekseev/bean-simulation/commit/5018ba00b6ceafdacee25f867211bb8e2f14b6b23b38831205c5693e3bc72013))


### Documentation

* show just the shared skill installation path ([23a9f94](https://github.com/salekseev/bean-simulation/commit/23a9f941b5e6f14f5e412ce7437db6daba2933dc899bb46856fcce492fbabffc))
* use one shared .agents/skills install for Cursor and Grok Build ([56d5fad](https://github.com/salekseev/bean-simulation/commit/56d5fad1cc38ab7828af86082c99480581084725ce0ef281f75296c9431d9796))
