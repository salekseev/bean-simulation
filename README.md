<!-- SPDX-License-Identifier: MPL-2.0 -->
# Bean Simulation

Study coffee bean flow through CAD geometry. The distribution is
`bean-simulation`; Python code continues to use `import beansim`.

The NumPy core builds five-sphere and mesh beans, places seeded fills and
measures first crossings and opposed loads. The nominal 10.5 × 7.5 × 5.5 mm,
0.15 g bean, friction and soft contact stiffness are hypotheses, not measurements.
Calibrate on your beans and wall material before using a result for design acceptance.
Coordinates are millimetres, grams, seconds, +Z up and XYZW rotations.

Originally extracted by the copyright holder from the Doser BeanSim library
at revision `5061dcf1ecd790e7219b541d3e85d241dd6cef17`. This standalone
implementation is licensed under [MPL-2.0](LICENSE); prior distributions
keep their original terms. No device models or solver binaries are bundled.
