# cg2271-zephyr

[CG2271 mini project](https://github.com/shenghaoc/cg2271-mini-project) (FRDM-KL25Z robot car), moved from Keil RTX5 to [Zephyr](https://docs.zephyrproject.org/latest/develop/application/index.html).

`src/main.c` is the original `main.c` with the smallest set of changes that makes it run on Zephyr:

- RTOS calls still use the CMSIS-RTOS v2 API, now provided by Zephyr's portability layer (`CONFIG_CMSIS_RTOS_V2`).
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
