# cg2271-zephyr

[CG2271 mini project](https://github.com/shenghaoc/cg2271-mini-project) (FRDM-KL25Z robot car), moved from Keil RTX5 to [Zephyr](https://docs.zephyrproject.org/latest/develop/application/index.html).

`src/main.cpp` is the original `main.c` moved step by step to Zephyr's own APIs and then to embedded C++20, with the behaviour kept:

- The threads, delays, mutex, semaphore, message queue and flags use the Zephyr kernel API. The CMSIS-RTOS v2 layer is no longer used.
- UART1 (the command input) is described in `boards/frdm_kl25z.overlay` and received through Zephyr's UART driver.
- The 16 LEDs are listed in the overlay and switched through Zephyr's GPIO driver.
- The wheels and the buzzer are listed in the overlay and driven through Zephyr's PWM driver (TPM0, TPM1, TPM2).
- Nothing in the application writes the MKL25Z4 registers directly.
- The overlay turns off the board peripherals that share the car's pins, including the UART0 console: PTA1/PTA2 drive two of the green LEDs.

## Build and flash

In a Zephyr workspace environment (`west`, Zephyr SDK, `ZEPHYR_BASE` set):

```
west build -b frdm_kl25z .
west flash
```

The workspace manifest pins Zephyr v4.5.1 for CI; the Zephyr SDK is 1.0.1.

## C++ in this firmware

The port uses only the parts of C++ that compile to the same static data and calls as C:

- `enum class` types for LED colour, LED state, the receiver command and note names, so unrelated values cannot be mixed up.
- `Hertz` and `DutyPercent`, small structs with explicit constructors, at the PWM boundary.
- `constexpr std::array` melodies and `static_assert`s for the dead-zone limits, the 100% duty bound and every note (and the motor) period fitting the 16-bit TPM at the overlay's 48 MHz / 128 prescaler clock.
- `constexpr` and `constinit` globals: the compiler rejects a global object that would need a run-time constructor.
- The header-only `src/zpp/` layer wraps `k_mutex` (with a scoped `LockGuard`), `k_event`, `k_msgq`, `k_sem`, `pwm_dt_spec` and `gpio_dt_spec`. Storage still comes from the `K_*_DEFINE` macros; the kernel wrappers hold references to it. The methods are `always_inline`, so the wrapper call sites compile to the raw Zephyr calls.
- `src/logic/` holds Zephyr-free headers for byte pairing, command decoding, the dead zone and the `|v - 128| / 2` duty calculation. They use no hardware headers and no virtual functions; the firmware reaches them through the same typed objects the host tests exercise.

`src/logic/` is plain C++ and is tested on the host, so the same logic can be checked on macOS without `native_sim`.

### C++ configuration and what is switched off

`prj.conf` sets `CONFIG_CPP=y`, `CONFIG_STD_CPP20=y`, `CONFIG_REQUIRES_FULL_LIBCPP=y` and `CONFIG_GLIBCXX_LIBCPP=y`. Exceptions (`CONFIG_CPP_EXCEPTIONS=n`) and RTTI (`CONFIG_CPP_RTTI=n`) are off because the firmware uses neither and they add code and tables. `CONFIG_STATIC_INIT_GNU` is Zephyr's option for running static constructors (enabled by `CONFIG_CPP`), but the map has no `.init_array` or `.ctors` entry from application code because every global is `constexpr` or `constinit`.

The minimal C++ library only provides `<cstddef>`, `<cstdint>` and `<new>` and adds `-nostdinc++`; `<array>` and the other C++ standard headers do not build with it. The full libstdc++ was enabled only for its header-only `std::array`; measured on this application it added no flash or RAM.

Not used anywhere in `src/`: exceptions, RTTI, `new`/`delete`, `malloc`, `std::vector`, `std::string`, `std::function`, iostream, virtual functions or heap allocation.

## Host tests

The host tests are a plain CMake project using GoogleTest (FetchContent, pinned to release tag v1.14.0). They build on macOS and Linux:

```
cmake -S tests/host -B build/host -DCMAKE_BUILD_TYPE=Release
cmake --build build/host --parallel
ctest --test-dir build/host --output-on-failure
```

The tests check all 65536 `(x, y)` pairs against reference functions transcribed from `src/main.c` at commit 3c41fa6 (lines 501-507 and 512-548), plus the byte-pairing sequences including the lost-byte case that keeps x and y swapped. CI builds `frdm_kl25z` with warnings as errors and runs these tests on Linux and macOS.

## Sizes

Measured with the Zephyr `Memory region` report after each commit, in bytes:

| Step | Change | Flash | RAM |
| --- | --- | ---: | ---: |
| Baseline (3c41fa6) | C port | 21460 | 9522 |
| 1 | Build as C++20 | 21520 | 9562 |
| 2 | Semantic types, melodies, static asserts | 21468 | 9498 |
| 3 | `zpp` wrapper layer | 21476 | 9498 |
| 4 | Pure logic, host tests and CI | 21500 | 9498 |
| 5 | Thread and app wiring | 21476 | 9498 |
| 6 | Documentation | 21476 | 9498 |

The RAM budget is 9522 B + 2% = 9712 B; the final image is 24 B below the original C build. The C++ build itself adds 40 B of RAM because `CONFIG_CPP` selects `CONFIG_NONZERO_SPINLOCK_SIZE` (C++ gives an empty struct size 1, so the kernel objects grow); moving the melodies from `.data` to `.rodata` recovers 64 B. Flash ends 16 B above the C baseline: the C++ build adds 60 B, and the later typed, wrapper and wiring changes save 44 B. There are no application `.init_array` or `.ctors` entries.
