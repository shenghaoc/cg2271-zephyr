# cg2271-zephyr

[CG2271 mini project](https://github.com/shenghaoc/cg2271-mini-project) (FRDM-KL25Z robot car), moved from Keil RTX5 to [Zephyr](https://docs.zephyrproject.org/latest/develop/application/index.html).

`src/main.c` is the original `main.c` moved step by step to Zephyr's own APIs, with the behaviour kept:

- The threads, delays, mutex, semaphore, message queue and flags use the Zephyr kernel API. The CMSIS-RTOS v2 layer is no longer used.
- UART1 (the command input) is described in `boards/frdm_kl25z.overlay` and received through Zephyr's UART driver.
- The 16 LEDs are listed in the overlay and switched through Zephyr's GPIO driver.
- The wheels and the buzzer are listed in the overlay and driven through Zephyr's PWM driver (TPM0, TPM1, TPM2).
- Nothing in `main.c` writes the MKL25Z4 registers directly any more.
- The overlay turns off the board peripherals that share the car's pins, including the UART0 console: PTA1/PTA2 drive two of the green LEDs.

## Build and flash

In a Zephyr workspace environment (`west`, Zephyr SDK, `ZEPHYR_BASE` set):

```
west build -b frdm_kl25z .
west flash
```

## native_sim

`boards/native_sim.overlay` gives `main.c` emulated stand-ins with the KL25Z
labels and numbering (`boards/car_emul.dtsi`): `zephyr,gpio-emul` ports
`gpioa`/`gpioc`/`gpiod`, `zephyr,fake-pwm` timers `tpm0`..`tpm2` counting at
375 kHz (48 MHz / 128, so MOD is 1499 at 250 Hz as on the board), and a
`zephyr,uart-emul` UART labelled `uart1`. `main.c` builds there unchanged:

```
west build -b native_sim .
```

## Tests

`tests/app` is a ztest suite that builds the app's own `main.c` (its `main()`
renamed to `car_main()` at compile time, since ztest owns `main()`), sends
command bytes into the emulated UART1 and checks the LED pins and every PWM
`set_cycles` call. Run it with twister:

```
$ZEPHYR_BASE/scripts/twister -T tests -p native_sim
$ZEPHYR_BASE/scripts/twister -T tests -p qemu_cortex_m0   # stack use per thread
```

The `qemu_cortex_m0` run (an ARMv6-M core with 16 KB of RAM, like the
KL25Z's Cortex-M0+) adds the thread analyzer and prints stack use for each
of `main.c`'s threads; the thread analyzer is not available on native_sim.
It uses the emulated drivers too, so the driver part of each call chain is
not the KL25Z's.

Two things the tests work around, both in `main.c`'s behaviour:

- `green_thread()` lights the green row in a loop with no sleep while the car
  is stopped. native_sim only advances time while the CPU idles, so the tests
  keep the car moving whenever `green_thread` runs, and suspend it while they
  test the stopped state.
- A command with `y` in the dead zone leaves the right wheels at their last
  duty (and likewise `x` for the left wheels); `test_03_drive` checks this as
  the current behaviour.

CI (`.github/workflows/build.yml`) runs in the official Zephyr CI image
(`ghcr.io/zephyrproject-rtos/ci:v0.29.4`), which provides SDK 1.0.1 and
the host packages.  It creates a v4.5.1 west workspace narrowed to the
modules this app needs, builds `frdm_kl25z` and runs both twister targets.

## Drivability simulation

`tests/drive` puts the real firmware in a closed loop with simple car,
human and Bluetooth-link models on native_sim and measures how often a
person gets round four simplified stand-in courses.  Scenario values are
run-time `--testargs` parameters, one binary is built per car protocol, and
`scripts/drive_sweep.py` plus `scripts/plot_drive.py` produce the CSV and
plots.  The model, all of its assumptions, the latest results and local
(Linux or macOS via Docker/OrbStack) run instructions are in
[docs/drivability.md](docs/drivability.md).
