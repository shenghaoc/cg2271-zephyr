# Repository guidance

cg2271-zephyr is a Zephyr port of the original Keil RTX5 CG2271 robot car.
It has one board, `frdm_kl25z`, and no hardware is available, so builds,
emulation and host tests verify it.
This file is the shared entry point for coding agents.
The linked documents define the project's rules.

- [README.md](README.md): the project, the state of the port and the build
  commands.
- [CONTRIBUTING.md](CONTRIBUTING.md) and its
  [writing section](CONTRIBUTING.md#writing): where changes go, reviews,
  behaviour, commits, verification, dependencies and privacy.
- [boards/frdm_kl25z.overlay](boards/frdm_kl25z.overlay): the pins and
  peripherals of the car.

Obey the rules in these documents that apply to your change.
Source code, tests and CI are the executable truth; fix documentation that
disagrees with them in the same change.
