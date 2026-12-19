# cg2271-zephyr

[CG2271 mini project](https://github.com/shenghaoc/cg2271-mini-project) (FRDM-KL25Z robot car), moved from Keil RTX5 to [Zephyr](https://docs.zephyrproject.org/latest/develop/application/index.html).

`src/main.c` is the original `main.c` with the smallest set of changes that makes it run on Zephyr:

- RTOS calls still use the CMSIS-RTOS v2 API, now provided by Zephyr's portability layer (`CONFIG_CMSIS_RTOS_V2`).
- GPIO, TPM (PWM) and UART1 are still driven through the MKL25Z4 registers directly. No devicetree overlay yet.
- The UART1 interrupt is connected with `IRQ_CONNECT`.
- The UART0 console is off, because PTA1/PTA2 drive two of the green LEDs.

## Build and flash

In a Zephyr workspace environment (`west`, Zephyr SDK, `ZEPHYR_BASE` set):

```
west build -b frdm_kl25z .
west flash
```
