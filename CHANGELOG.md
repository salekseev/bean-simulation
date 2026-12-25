# Changelog

## [0.5.0](https://github.com/salekseev/bean-simulation/compare/v0.4.2...v0.5.0) (2026-12-25)


### Features

* **dynamics:** add opt-in BEANSIM_GPU_SLOTS concurrency cap and GPU batching guidance ([#21](https://github.com/salekseev/bean-simulation/issues/21)) ([e228de1](https://github.com/salekseev/bean-simulation/commit/e228de16b058c2ca90895dea199a77c9cf601479069d3eff8927da02b0394259))

## [0.4.2](https://github.com/salekseev/bean-simulation/compare/v0.4.1...v0.4.2) (2026-12-25)


### Bug Fixes

* **deme:** ensure every mesh patch appears in leading triangles ([#19](https://github.com/salekseev/bean-simulation/issues/19)) ([3f51020](https://github.com/salekseev/bean-simulation/commit/3f510200ec4ef748febbcb3e4fefde69b9e9bb0cc9cfb4ac9f54122a1bcd5d4e)), closes [#18](https://github.com/salekseev/bean-simulation/issues/18)

## [0.4.1](https://github.com/salekseev/bean-simulation/compare/v0.4.0...v0.4.1) (2026-12-24)


### Bug Fixes

* **xpbd:** recentre pours, fix moving-wall friction, and expose contact matching ([#16](https://github.com/salekseev/bean-simulation/issues/16)) ([a52ac45](https://github.com/salekseev/bean-simulation/commit/a52ac45393457ea80d7fd0528d9fca05c8c6188a331ee450546d07da42149198)), closes [#15](https://github.com/salekseev/bean-simulation/issues/15) [#14](https://github.com/salekseev/bean-simulation/issues/14)

## [0.4.0](https://github.com/salekseev/bean-simulation/compare/v0.3.0...v0.4.0) (2026-12-21)


### ⚠ BREAKING CHANGES

* removed [cpu] and [xpbd] extras, dynamics.cpu(), --backend cpu, and cpu/moving args from study.select_backend(). Install bean-simulation[deme] for DEME (default) or bean-simulation[newton] for --backend xpbd and bean_simulation.newton.

### Documentation

* **skill:** expand bean-simulation skill with visual feedback loop and guardrails ([9757969](https://github.com/salekseev/bean-simulation/commit/975796989331f7da65d0c2e97714ab333f7824f78a51b919500e5aaf25be03e1))


### Code Refactoring

* drop [cpu] PyBullet backend and fold [xpbd] extra into [newton] ([a51438a](https://github.com/salekseev/bean-simulation/commit/a51438a6db1b166d1548027bcf0a13ade3bef2db4da5f08d40f1e0ec2881e8f5))

## [0.3.0](https://github.com/salekseev/bean-simulation/compare/v0.2.0...v0.3.0) (2026-12-21)


### Features

* **detection:** add scene geometry checks, multi-bean bridges, settling anomalies, and in-flight attribution ([ab4aa8f](https://github.com/salekseev/bean-simulation/commit/ab4aa8ff3f356f0fa8824b03abd55285b13a15a915e03f1c608882cd9af8b349))
* optimize DEME/XPBD solvers, expand detection, extract replay template, and add OpenUSD export ([383cfbc](https://github.com/salekseev/bean-simulation/commit/383cfbc8d8070f902b1825fa72127e8c28c312fd40868aa5f521db7a972729a7))
* **solvers:** optimize DEME with multi-seed batching, fix pivot motion, and add XPBD CLI backend ([3141524](https://github.com/salekseev/bean-simulation/commit/314152419ddb509797c5fe920272be8a9fb049bd3530d2225facd9e438ecb395))
* **viz:** extract packaged replay HTML template and add OpenUSD (.usda) export ([62a85b5](https://github.com/salekseev/bean-simulation/commit/62a85b534413314b025f528726475f9cf2f0b3267f324a3e13a5160c4a05d764))


### Documentation

* document XPBD CLI backend, DEME batching, OpenUSD export, and detection helpers ([8ad431c](https://github.com/salekseev/bean-simulation/commit/8ad431c3169ebfc1f02893e8e974d42a7902b1071481516a6e6b69ad1865bc53))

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
