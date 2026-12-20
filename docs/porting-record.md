# CG2271 robot car: porting the Keil RTX5 firmware to Zephyr

**20 December 2026 · Shenghao Chen**  
**Port baseline:** [`shenghaoc/cg2271-zephyr` at `3c41fa6`](https://github.com/shenghaoc/cg2271-zephyr/tree/3c41fa6)  
**Original baseline:** [`shenghaoc/cg2271-mini-project` at `5222163`](https://github.com/shenghaoc/cg2271-mini-project/tree/5222163)

> **Status:** The port uses Zephyr's native kernel API and Zephyr's UART, GPIO and PWM drivers. The repository records clean builds. Nobody has **run the firmware on an FRDM-KL25Z board**. Thus the hardware timing, the pin behaviour and the motor operation are not verified.

## Summary

The original CG2271 car firmware was one `main.c` application for the FRDM-KL25Z. It used Keil MDK, RTX5 through CMSIS-RTOS2, and MicroLIB. The Zephyr port started at `f99ec75`, which imports that file without changes. Twenty commits later, `3c41fa6` removes all of the CMSIS-RTOS2 compatibility layer. The resulting `src/main.c` uses Zephyr's kernel API. The board overlay gives the UART1, GPIO and TPM PWM resources to Zephyr's drivers.

At `3c41fa6`, `src/main.c` has no direct MKL25Z4 register access and no CMSIS API calls. In most places, the port keeps the original thread logic and command logic. It also fixes some defects that the conversion found. The final commit says that the application builds without warnings. It also says clearly that nobody **ran** it.

The most important historical finding is about the original clock configuration. The available Keil project files strongly suggest that the 2020 firmware used the KL25Z reset clocks. These clocks are 20.97152 MHz for the core and 10.48576 MHz for the bus. The PWM calculations assume a 48 MHz core clock. If this reconstruction is correct, the motors ran at approximately 109 Hz, not 250 Hz. The buzzer then played at approximately 0.437 times the intended pitch.

This finding is a high-confidence inference, not a proven fact. Nobody committed the final Keil RTE folder. Thus the exact files of the final build are not available.

The Zephyr port configures a 48 MHz core clock and describes the TPM counter source as 48 MHz. The SoC source and the clock-driver source support this value, but nobody has measured it on a board. The port also corrects a probable error in Zephyr's description of the KL25Z TPM clock in the devicetree. The TPM counter source is 48 MHz. But the SoC devicetree originally gave the 24 MHz bus clock to the PWM driver.

The port does not meet every requirement of the later public specification that this record uses for comparison. The remaining problems are as follows:

- The original command protocol has no framing and no recovery.
- The green LED thread does a busy loop when the car is stopped.
- When only one slider is in the dead zone, that side can keep its previous motor duty.
- The car does not stop automatically when the commands stop.
- On the first slider movement, the App Inventor app sends zero for the other slider. This value is the same as the firmware's connect command, and it can cause a movement that the user did not intend.

## Scope and evidence labels

This record uses four labels for its statements:

- **Repository-verified:** you can see it in the cited source tree, commit, or diff.
- **Source-derived:** calculated from the repository source and the reference manual, but not measured on hardware.
- **Historical inference:** the most probable explanation from the remaining project files and the related course material. Missing files prevent proof.
- **Unverified:** a check needs a board, the original final build artefacts, or a course document that is not available.

The checks for this record used these sources directly:

- Both repositories and their full commit histories.
- The 28 March 2020 prototype archive of the Keil project.
- The App Inventor project file (`.aia`).
- The FRDM-KL25Z user's manual and pinout sheet.
- The KL25 reference manual.

This record describes the 2020 run from still frames of the team's demonstration video. Two sources were not available. The first is the final Keil RTE folder, which nobody committed. The second is the AY2019/20 Sem 2 course handouts and specification, which are not public.

## Projects and baselines

| | Original | Zephyr port |
|---|---|---|
| Repository | [`cg2271-mini-project`](https://github.com/shenghaoc/cg2271-mini-project) | [`cg2271-zephyr`](https://github.com/shenghaoc/cg2271-zephyr) |
| Baseline | `5222163` (13 June 2020) | `3c41fa6` (19 December 2026 UTC) |
| Board | FRDM-KL25Z | `frdm_kl25z` |
| Runtime | Keil RTX5 via CMSIS-RTOS2 | Zephyr native kernel API |
| Peripherals | Direct MKL25Z4 register access | Zephyr UART, GPIO and PWM drivers |
| Build result | Original Keil project | Builds without warnings, as the final commit records |
| Hardware run | Car demonstrated in 2020 | Not run on a board |

The port's import commit, [`f99ec75`](https://github.com/shenghaoc/cg2271-zephyr/commit/f99ec75), says that its `main.c` is byte-for-byte identical to the original file at `5222163`. GitHub's compare endpoint reports exactly 20 commits from `f99ec75` to `3c41fa6`.

### Original repository history

The original repository has 105 commits between 26 March and 13 June 2020. Ninety-eight of them occur in the main development period, from the evening of 22 April to 26 April. Most commits are small edits. Thus the history shows many saved steps, not a sequence of separate engineering phases.

| Date (2020) | Commits | Main changes |
|---|---:|---|
| 26 March | 2 | Keil project and RTE setup (`a269ec1`) |
| 28 March | 2 | Template initialisation and GPIO pins |
| 2 April | 2 | Basic UART1 (`6e51f1f`) and PWM (`cbdb7f9`) |
| 22 April | 5 | “Make program compilable” (`2267e5a`) and first event flags |
| 23 April | 40 | Threads, LEDs, tunes, motor outline, message-based coordinates and signalling changes |
| 24 April | 30 | PWM channels, UART pairing, event fixes, pin changes and mux corrections |
| 25 April | 8 | Connecting threads terminate; pairing simplified |
| 26 April | 15 | Command bytes, “brain” refactor, motor integration and final update |
| 13 June | 1 | Remove a shadowed delay from `red_thread` (`5222163`) |

The first name of the repository was `cg2271-rtos-mini-project`. The merge commit `8d83a47` shows this name.

## How the original firmware worked

The car is a robot with four motors and four-wheel drive. It uses skid steering. The firmware controls the left motor group and the right motor group independently. The front row of LEDs is green, and the rear row is red. TPM0 and TPM2 supply the eight PWM outputs for the wheels. TPM1 drives the buzzer.

The final Zephyr implementation has eight threads:

- The application thread, which receives the commands.
- The wheel-control thread.
- The connecting-tone thread and the connecting-flash thread.
- The connected-tone thread.
- The finish-tone thread.
- The red LED thread and the green LED thread.

The original used CMSIS-RTOS2 thread objects and thread flags. The port uses statically defined Zephyr threads and Zephyr event objects.

### Event and thread signalling history

In the final design of the original, the code signals five threads with CMSIS thread flags. The code calls these five thread IDs `finish_tone_flag`, `connecting_tone_flag`, `connecting_flash_flag`, `main_flag` and `wheel_control_flag`. The other threads have no thread flags. One shared event-flags object, `moving_flag`, completes the design.

The port replaces the five thread-flag targets with five statically defined `k_event` objects that have the same names. With `moving_flag`, `3c41fa6` has six `K_EVENT_DEFINE` objects. The original design changed through these rewrites:

- `5790561` added an event flag for the connection. `39bb0ae` changed the flags again for the LED flash.
- `32b23d9` and `e54397b` moved the signals to thread flags.
- `1e24b35` added `osFlagsNoClear`, because the code had to wait for a bit without clearing it. For the related clear-on-wait behaviour, the Zephyr port uses `k_event_wait_safe()`. The Zephyr documentation says that this API waits for the returned event bits and clears them in one atomic operation ([Zephyr event API](https://docs.zephyrproject.org/latest/doxygen/html/group__event__apis.html)).
- `44c7c89` and `e5986aa` used suspend and resume to switch between the green LED threads.
- `03522b7` prevents the suspension of a thread that holds `greenMutex`. `constant_green_thread` suspends itself before it takes the mutex.
- `4f7759d` and `0023a25` corrected how the LEDs mix and how they return to their previous state.
- `eba342c` removed the connected flag. The connecting threads start the threads that follow them, and then they terminate.

### UART command protocol

The firmware receives two bytes and uses them as `x` and `y`. The pairing logic changed several times:

1. Until `15f3526`, the ISR read `UART1->D` two times in one interrupt. It used the second value as `y`.
2. `15f3526` kept the first byte and paired it with the byte from the next interrupt.
3. `7e8b06b` added a pairing window of 10 ticks (10 ms). If the second byte arrived outside the window, it started a new pair. At this stage, connect and finish were single-byte commands (`0x01` and `0x02`).
4. `fc7e677` changed all messages, including the commands, to two bytes. The probable reason is that the app sends the values of both sliders on each change. This reason about the app is an inference.
5. `1c53fc9` removed the time window and used a `has_prev` toggle instead.
6. `6ec4e27` changed connect to `x = 0x00` and finish to `x = 0x01`. It also set the dead zone to `0x72..0x8E`.

The final toggle has no framing and no resynchronisation. If an odd number of bytes is lost or added, the pair boundary moves. Then the firmware reverses `x` and `y` in every pair that follows. This continues until another byte error changes the parity again. The Zephyr port keeps this protocol and this weakness.

### Pin and queue history

The pin definitions for the wheels changed many times. Before `a086ddd`, the six TPM0 outputs used PTE29, PTE30, PTE31, PTE24, PTE25 and PTA0. `a086ddd` changed the names of the defines to PTD0..PTD5, but it did not update the original PORTE/PORTA mux operations. `8361594` set the final assignments to PTE29..31, PTE24, PTE25 and PTD5. `0a03675` moved PTE24/PTE25 to PTC1/PTC2.

Until `c87ef38`, the code configured PTC1, PTC2 and PTD5 as ALT3. The KL25Z pin table gives TPM0_CH0, TPM0_CH1 and TPM0_CH5 on these pins to ALT4. On PTD5, ALT3 is UART2_TX. `c87ef38` corrected the mux to ALT4.

The message queue from the UART to the application has a depth of one. `a086ddd` increased `MSG_COUNT` from one to two. `c2eccee` set it back to one, and it also removed a draft of the steering logic that used `pow()`. The Zephyr port keeps the queue with one entry. The ISR puts messages without blocking, so it drops a packet when the queue is full.

## Port progression

Each stage moved one peripheral from direct register control to a Zephyr driver. At the final commit, one Zephyr driver controls each peripheral. One intermediate state had an overlap. After `b93d2ac`, Zephyr's UART driver initialised UART1 at boot, and `initUART1()` in `main.c` then configured the same registers again. `c2ca053` removed this duplicate initialisation.

| Commit | Stage | Change |
|---|---|---|
| `f99ec75` | Import | Import the original `main.c` byte-for-byte. It does not build as a Zephyr app yet. |
| `9867799` | Initial build | Create the Zephyr app layout. Use the CMSIS-RTOS2 compatibility layer temporarily. Remove `osKernelInitialize`, `osKernelStart` and the final spin loop. Adapt the register names and the message priority. |
| `110897e` | Interrupt | Connect UART1 with `IRQ_CONNECT` and enable its IRQ. |
| `fa30357` | Baud clock | Calculate the UART divisor from Zephyr's bus-clock driver, not from `DEFAULT_SYSTEM_CLOCK / 2`. The code change is correct. The remaining Keil project files do not support what the commit message says about the Keil clock. |
| `9b419a1` | Initialisation order | Enable UART reception only after the queue, the events and the threads exist. |
| `ecd889e` | Sound | Make `generateSound(0)` give silence, not a division by zero. |
| `0a5d6a8` | Devicetree | Disable UART0, SPI0, SPI1 and ADC0, because their board defaults use the same pins as the car. |
| `b93d2ac` | UART | Describe UART1 in the overlay and enable the serial driver. This is an intermediate state, and some initialisation occurs two times. |
| `c2ca053` | UART | Move reception to Zephyr's UART callback/FIFO API, and remove the hand-written UART register setup. Read the bytes that arrived before the callback was enabled. |
| `01d4331` | Interrupt | Set the UART interrupt priority back to 2, because the driver conversion changed it. |
| `92be8f6` | GPIO | Describe the 16 LEDs in the overlay, and drive them through Zephyr's GPIO driver. |
| `6c4134d` | PWM | Describe TPM0, TPM1 and TPM2 and their pins in the overlay. |
| `ec58831` | TPM clock | Connect the TPM nodes to the 48 MHz counter clock source, not to the 24 MHz bus clock. This is source-derived and not measured on a board. |
| `5b72cfc` | Wheel PWM | Move the TPM0 and TPM2 wheel outputs to Zephyr's PWM driver. Set every wheel output to 0% duty at start. |
| `9bd92b1` | Buzzer PWM | Move the buzzer to Zephyr's PWM driver, and remove its direct register writes. |
| `9a8a6ea` | Kernel | Replace `osDelay()` with `k_msleep()`. |
| `f47303a` | Kernel | Define the mutex and the semaphore statically as Zephyr kernel objects. |
| `b08b941` | Kernel | Define the message queue for coordinates statically with `K_MSGQ_DEFINE`. |
| `5ac33ae` | Kernel | Replace the moving event flag with a Zephyr event object. |
| `748aa11` | Kernel | Define the thread events and eight static threads. Replace the waits on CMSIS thread flags with waits on Zephyr events. |
| `3c41fa6` | Kernel | Remove the CMSIS-RTOS2 compatibility layer and its Kconfig options. |

The imported original file had 644 lines. The final `src/main.c` has 581 lines. This change in line count does not measure functional equivalence. The important result is that the final application does not write to peripheral registers directly.

### Kernel and peripheral control at the final commit

At `3c41fa6`:

- **Kernel:** the code uses `k_thread`, `k_msleep`, `k_mutex`, `k_sem`, `k_msgq` and `k_event` directly. The compatibility layer is disabled and removed from the source.
- **UART1:** described in `boards/frdm_kl25z.overlay`. The code receives data through Zephyr's interrupt-driven UART API.
- **LEDs:** described as GPIO lists in the overlay. The code drives them through `gpio_pin_configure_dt()` / `gpio_pin_set_dt()`.
- **Wheels and buzzer:** described through PWM devicetree specs. The code drives them through `pwm_set_cycles()`.
- **Timing configuration:** a 1 ms system tick and a 5 ms time slice. These values are the same as in the original `RTX_Config.h` (`OS_TICK_FREQ 1000`, and round robin with `OS_ROBIN_TIMEOUT 5`). `a269ec1` and the 28 March 2020 prototype contain these values.

An earlier build report gave 21,460 bytes of flash and 9,522 bytes of RAM. This report came from the development session, not from a build artefact in the repository. Thus this record does not give these values as verified measurements.

## Findings: inherited defects, fixed defects, and remaining risks

### Existing defects that the port found

| Problem | Original behaviour | Port status |
|---|---|---|
| `generateSound(0)` divides by zero | The silence request called `modValue(0)`, which calculates `375000 / 0`. The divide helper of the Keil build returned 0, so the result was silent by accident (inferred; see below). | Fixed: the port sets the buzzer pulse to zero and returns before the division. The exact Keil runtime behaviour is specific to that toolchain. It is not C language behaviour, because signed division by zero is undefined in C. |
| The UART RX interrupt was enabled before the RTOS objects existed | The original `main()` called `initUART1()` before it created `coordMsg` and `main_flag`. A byte that arrived in that interval could go to objects that were not initialised, and the byte could be lost. | Fixed: the port calls `initUART1()` last, after the static objects and the threads exist. |
| UART has no framing | A lost byte or an added byte can move the two-byte pairing for an unlimited time. | Kept. |
| One slider in the dead zone keeps its previous motor duty | If only one slider is in `0x72..0x8E`, the firmware does not post the event for that side. Thus that side keeps its old PWM duty. | Kept. |
| The green LED thread does a busy loop when the car is stopped | The stationary branch turns on all green LEDs and repeats immediately, without a sleep. | Kept. |
| A finish-tone command before the connection is lost | The finish-tone thread and its event are not ready until the connecting sequence completes. | Kept intentionally. The port clears the event immediately before it starts the finish-tone thread. Thus a static event object does not keep an early request. |
| No command timeout | When the phone stops sending commands, the motor duty stays at the last requested value for an unlimited time. | Not fixed. Thus the firmware does not meet requirement B3 of the later public specification that this record uses for comparison. |

The `ecd889e` commit message records that the division returned 0 with the Keil toolchain. It also records that GCC sees the constant zero divisor and compiles the call into a trap instruction. The Keil result is an inference. Nobody traced it in the final Keil binary, which no longer exists. In all cases, signed division by zero is undefined behaviour in C. Thus the Keil result came from that runtime, not from the language.

### The first-touch problem in the app

The App Inventor blocks (`Screen1.bky` in `RCar_most_recent.aia`) set both `leftValue` and `rightValue` to zero at start. When either slider moves, the app sends both values. The sliders go from 2 to 255 and start at 128. Connect sends `(0, 0)`, and Music sends `(1, 1)`. The results are as follows:

- The first movement of the right slider sends `(0, r)`. The firmware reads `x == 0` as Connect, and it starts the connection tone and flash sequence again.
- The first movement of the left slider sends `(l, 0)`. The firmware reads `y == 0` as full reverse on the right side: `(128 - 0) / 2 = 64` duty.

This problem comes from a conflict between the app protocol and the firmware protocol. It is not a defect that is specific to Zephyr.

A robust fix has two parts. The app must set both values to 128 at start. The firmware must reject movement commands until the car is connected. For a long-term fix, use an explicit framed command protocol. Then the firmware cannot read a slider value as a command byte.

The author built the app in the App Inventor blocks editor from the RCar App Inventor template. The About screen of the app shows “© 2018 RCar”. Before you commit or redistribute the `.aia` file, check the licence of the RCar template.

### Additional review findings in the final source

These findings are different from the historical findings above:

1. **Initialisation failures give no indication.** `initGPIO()`, `initPWM()` and `initUART1()` can return early if a device is not ready or if the callback registration fails. These functions do not return a status to their callers, and `main()` continues to start the application. A future failure path must stop the car in a known safe state and show a clear not-ready indication.
2. **The queue put and the event post are not one atomic operation.** `uart1_isr()` calls `k_msgq_put()` with `K_NO_WAIT`. Then it posts `main_flag`, whatever the result of the put. The failure sequence is as follows:
   1. `k_event_wait_safe()` in `app_main()` returns and clears the `main_flag` bit.
   2. Before `app_main()` calls `k_msgq_get()`, a second packet arrives. The queue is full, so the put fails and the ISR drops the packet.
   3. The ISR posts `main_flag` again, so the bit is set again.
   4. `app_main()` reads the first packet. On the next loop, the wait returns immediately, but the queue is empty.
   5. `k_msgq_get()` with `K_FOREVER` blocks until the next packet arrives.

   Thus the ISR loses a packet without a record, and the event no longer agrees with the queue contents. Post the event only after a successful put, and count the dropped packets. Keep the queue depth as a separate decision (see item 3).
3. **Do not increase the queue depth only by a change to `MSG_COUNT`.** `main_flag` is a bit event, so the arrivals of many packets can merge into one wake-up. If you make the queue deeper, `app_main()` must read all queued packets after it wakes up. Alternatively, the notification between the producer and the consumer must use a counting mechanism.
4. **The code ignores most return values of the PWM, GPIO and UART operations.** The port must decide which errors are fatal and make these failures visible. Specifically, the code must not treat a failed PWM update as a successful motor command.
5. **Some source comments are out of date.** The original comment for the UART setup says “Set baud rate to 4800 baud”. The actual `BAUD_RATE` constant is 9600. The code uses 9600. Correct the comment in each historical presentation of the source.

## Clock reconstruction

### Probable clock in the 2020 Keil build

The strongest remaining evidence points to the KL25Z reset configuration:

- On 26 March 2020, the original repository committed an unmodified `system_MKL25Z4.h` in its RTE folder (`a269ec1`). The header does not change in any commit up to `43b0b9e`, which removed the RTE folder on 23 April. The header never defines `CLOCK_SETUP`.
- At `5222163`, the final `mini-project.uvprojx` has empty C/C++ `Define` fields and uses MicroLIB (`useUlib` 1).
- The 28 March 2020 prototype archive has the same stock header without `CLOCK_SETUP`. Its linked `SystemInit` is 8 bytes (`Listings/mini-project.map`), which is too small to program the PLL.
- The Keil device-pack file `system_MKL25Z4.c` applies the PLL setup only when `CLOCK_SETUP` is defined. The fallback value in the stock header is `DEFAULT_SYSTEM_CLOCK = 20971520u`.
- The final RTE folder is not in the repository or in any remaining copy. Thus a local copy for the final build possibly had a different header from the committed header.

This evidence makes the reset clocks the most probable configuration. But it does not prove what was compiled on 26 April 2020.

### Clock values and resulting PWM

The reconstruction of the KL25 reset clocks gives these values:

- Core clock: 20,971,520 Hz from the FLL.
- Bus clock: 10,485,760 Hz after the divide-by-two bus divider.
- The original `initPWM()` selects `TPMSRC = 1`. With the reset value of `PLLFLLSEL`, the TPM counter source is the FLL clock.
- The original prescaler is 128. This gives `20,971,520 / 128 = 163,840` TPM counts per second.

The original `modValue()` assumes 375,000 counts per second, which is `48,000,000 / 128`. For a motor frequency of 250 Hz, it calculates `MOD = (375000 / 250) - 1 = 1499`. A TPM counter that counts from zero through MOD uses 1,500 counter ticks. At the reconstructed reset rate, the output is thus:

`163,840 / 1,500 = 109.23 Hz`

This value is approximately 0.4369 times the intended frequency. A nominal 440 Hz A4 note becomes approximately 192.30 Hz. This is approximately 14.3 semitones (1.19 octaves) lower. This clock difference does not change the duty percentage. It changes only the PWM frequency.

| Quantity | 48 MHz TPM source assumed by the code | Reset-clock reconstruction | Result |
|---|---:|---:|---|
| TPM source | 48,000,000 Hz | 20,971,520 Hz | 0.437× |
| TPM rate after /128 | 375,000 counts/s | 163,840 counts/s | 0.437× |
| Motor PWM (`MOD = 1499`) | 250 Hz | 109.23 Hz | 0.437× |
| A4 buzzer note (`MOD = 851`) | 440 Hz | 192.30 Hz | 0.437× |
| UART bus clock | 24,000,000 Hz | 10,485,760 Hz | Different divisor, but still close to 9600 baud |

### Why the UART could still work

The original code calculates the UART divisor from `DEFAULT_SYSTEM_CLOCK / 2`. At the reset clocks, this value is also the actual bus clock: 10,485,760 Hz. The integer divisor 68 gives approximately 9,637.65 baud, which is approximately +0.39% from 9600. With the 24 MHz bus clock in Zephyr, the divisor 156 gives approximately 9,615.38 baud, which is approximately +0.16%. Both values are sufficiently close to explain a working Bluetooth serial link. Thus the UART operation does not prove that the 2020 firmware used the 48 MHz clock.

### Correction to `fa30357`

The change in [`fa30357`](https://github.com/shenghaoc/cg2271-zephyr/commit/fa30357) is correct. The Zephyr port must get the bus clock from the active clock configuration, not from a default value in a toolchain header. The commit message says that the `DEFAULT_SYSTEM_CLOCK` of the Keil project was 48 MHz. The remaining project evidence above points to a different value. Keep the fix, but correct the historical explanation. A rewrite of the commit needs a deliberate decision about history, and the port does not need it to work.

### TPM clock description in Zephyr

The Zephyr KL25Z SoC devicetree originally gives the bus clock (24 MHz) to TPM0/1/2. The SoC initialisation selects `TPMSRC = 1`, which uses the PLL/FLL-select source. In the FRDM-KL25Z clock configuration, that source is MCGPLLCLK/2 = 48 MHz. Thus the count rate that the PWM driver reports must be based on 48 MHz, not on the 24 MHz bus clock.

The `ec58831` change connects the TPM nodes to clock name 5 (`kCLOCK_PllFllSelClk`). It keeps the original gate offsets and bits. This change agrees with the clock selection in the SoC source and with the `get_cycles_per_sec()` calculation in the driver. The generated devicetree and the build output confirm it, but no oscilloscope or board measurement confirms it. Thus this record calls it a devicetree mismatch that the source confirms, not a defect that hardware measurement confirms.

Related driver and API references: [Zephyr MCUX TPM PWM driver](https://github.com/zephyrproject-rtos/zephyr/blob/main/drivers/pwm/pwm_mcux_tpm.c), [Zephyr PWM backend API](https://docs.zephyrproject.org/latest/doxygen/html/group__pwm__interface__backend.html), and [NXP MCUXpresso TPM driver documentation](https://mcuxpresso.nxp.com/api_doc/dev/1029/group__tpm.html). Record the exact Zephyr and MCUXpresso source revisions of the build in the build environment. Do this before you treat a driver-specific timing claim as fully reproducible.

## Specification comparison

The project specification for the original semester, AY2019/20 Sem 2, is not in any public repository. Thus the comparison below uses the AY2020/21 Sem 1 “Mini Project (Updated 3rd September 2020)” specification. Its requirement checklist has the same text in the later AY2020/21 Sem 2, AY2021/22 Sem 1 and 2025 copies. The 2019/20 requirements are probably the same. But this is not proven without the actual document of that semester.

| Item | Later public specification | Original firmware and port |
|---|---|---|
| A1 | Connect over Bluetooth with the app | The app sends the connect command `(0, 0)`. |
| A2 | Two green flashes on connection | Two cycles of 1 s on and 1 s off. |
| A3 | Unique connection tone | Two notes of 1.75 s each, then 0.5 s of silence. |
| B1 | Forward, backward, left and right | Two sliders control the left motor group and the right motor group independently. |
| B2 | Curved turns during movement | Different values on the left slider and the right slider. |
| B3 | Stop when no command arrives | **Not met.** The last motor duty stays active for an unlimited time. |
| C1 | Green running indication | All green LEDs go off for 1 s. Then one green LED comes on for 1 s. The lit LED moves every 2 s, with a dark interval between. It starts at index 1 (`green_thread`). |
| C2 | All green LEDs on when stationary | Done, but through a busy loop. |
| C3 | Red 500 ms on and 500 ms off during movement | Done. |
| C4 | Red 250 ms on and 250 ms off when stationary | Done. |
| D1 | Song plays continuously after connection | A melody of eleven notes repeats, with 1 s for each note. |
| D2 | Unique finish tone | The Music command `(1, 1)` requests the finish tone of two notes. |
| RTOS | Multiple concurrent tasks and serial ISR | Application, wheel, LED and tone threads, and a UART interrupt callback. |

The clock problem changes the pitch of D1 and D2. It does not change the note order or the timing delays. With the reset-clock reconstruction, the notes are approximately 1.19 octaves lower.

## 2020 assessment context

The author kept two announcements from the lecturer. They describe the COVID-period assessment arrangement for AY2019/20 Sem 2:

- A filmed assessment replaced the live assessment. Each team made a short requirements video. This video showed every requirement and a run through a simple maze. It was separate from the submission video.
- Each team built its own maze at home. The lecturer proposed a later competition in the school, for the time when normal access started again. This competition had two mazes and a leaderboard for each maze.

The team's video, “CG2271 Demo Video”, shows a course on a wooden floor, marked with tape. Bottles and a tape roll are the slalom obstacles. Two helmets are the far turning points, and a line marks the start and finish. The car does a slalom, goes around the helmets, and returns through the slalom. Then it plays the finish tone. The video frames do not show the exact obstacle spacing and distances clearly.

The specification of the original semester, its updated specification and the instructions for the requirements video are not public. GitHub has eight CG2271 repositories that were created between February and April 2020, including this project's repository. None of them contains course documents.

## Open work

The order below puts safe and predictable behaviour before cosmetic cleanup.

### Correctness and safe stopping

- [ ] Fix the first-touch slider conflict. Set both app values to 128 at start.
- [ ] Reject movement commands until the car is connected.
- [ ] Implement B3: stop all motor outputs when no command arrives within a defined timeout.
- [ ] Also stop all motor outputs on disconnection and on initialisation failure.
- [ ] Change the dead-zone handling so that each received packet updates both motor sides.
- [ ] Set the duty of a side to zero when its value is in the dead zone.
- [ ] Replace the unframed two-byte toggle protocol with a framed protocol.
- [ ] Make sure that the framed protocol finds packet boundaries and recovers after a lost or added byte.

### Runtime robustness

- [ ] Remove the busy loop in the green LED thread for the stopped state.
- [ ] To do this, wait for a change of state or sleep between updates.
- [ ] Report peripheral readiness failures and configuration failures. Do not return silently from the initialisation helpers.
- [ ] Check the return values of the queue put and of the peripheral operations.
- [ ] In `uart1_isr()`, post `main_flag` only after `k_msgq_put()` succeeds.
- [ ] Count the packets that the ISR drops when the queue is full.
- [ ] Define what occurs on queue overflow and on PWM failure.
- [ ] If you change the queue depth, change the consumer to read all queued packets.
- [ ] Alternatively, use a counted wake-up mechanism. A change to `MSG_COUNT` alone is not sufficient, because event bits merge.
- [ ] Make sure that `buzzerMutex` protects every access to `buzzer_period`.
- [ ] Add a named `BUZZER_IDLE_FREQ`/idle-period definition.
- [ ] Decide if `modValue()` must return an error type, not `0`, when a clock query fails.
- [ ] Add a clear LED indication for a not-ready state or a fault.

### Hardware and provenance

- [ ] File an upstream Zephyr issue for the mismatch in the KL25Z TPM clock description.
- [ ] In that issue, say clearly that the analysis is source-derived and not measured on a board.
- [ ] Record the exact Zephyr, hal_nxp and MCUXpresso revisions of the successful build.
- [ ] Check the licence of the RCar App Inventor template before you commit or redistribute the `.aia` file.
- [ ] Keep the correction to the commit-message explanation of `fa30357` in the project record.
- [ ] Do not rewrite published history for this correction without a deliberate decision.

## References and provenance

### Source repositories and key commits

- Original Keil project at [`5222163`](https://github.com/shenghaoc/cg2271-mini-project/tree/5222163).
- Zephyr port at [`3c41fa6`](https://github.com/shenghaoc/cg2271-zephyr/tree/3c41fa6).
- [`f99ec75`](https://github.com/shenghaoc/cg2271-zephyr/commit/f99ec75): byte-for-byte import of the original source.
- [`9867799`](https://github.com/shenghaoc/cg2271-zephyr/commit/9867799): first Zephyr application build.
- [`fa30357`](https://github.com/shenghaoc/cg2271-zephyr/commit/fa30357): correction of the UART clock source. The clock statement in the commit message is not accurate.
- [`ecd889e`](https://github.com/shenghaoc/cg2271-zephyr/commit/ecd889e): fix for silence without a division by zero.
- [`5b72cfc`](https://github.com/shenghaoc/cg2271-zephyr/commit/5b72cfc): conversion of the wheel PWM to the driver.
- [`ec58831`](https://github.com/shenghaoc/cg2271-zephyr/commit/ec58831): correction of the TPM counter clock source.
- [`3c41fa6`](https://github.com/shenghaoc/cg2271-zephyr/commit/3c41fa6): removal of the CMSIS-RTOS2 layer.

### Hardware, SDK and course documents

- NXP, *KL25 Sub-Family Reference Manual*, KL25P80M48SF0RM, Rev. 3, September 2012.
- NXP, *FRDM-KL25Z User's Manual*, Rev. 2.
- Keil/Freescale device pack `Keil.Kinetis_KLxx_DFP` 1.15.0; `system_MKL25Z4.h`, Rev. 2.5 (19 February 2015).
- “Lab2: Programming your Ports”, AY2021/22 Sem 1 copy. This record uses it as evidence that the documented step `CLOCK_SETUP 1` existed in that later semester.
- “Project Specifications_AY2021SEM1.pdf”, AY2020/21 Sem 1. This record uses it as the later public specification for the comparison above.
- The author's own archived files: `cg2271-rtos-mini-project.zip` (28 March 2020 prototype), `RCar_most_recent.aia` (App Inventor project) and `FRDMKL25ZUM.zip` (board manual and pinouts). The final Keil RTE folder and the specification of the original semester do not exist in any remaining copy.

### Limits of the historical comparison

The checks for this record read 116 public CG2271 repositories, without changes to them. Approximately 50 of them are KL25Z car projects that contain a `system_MKL25Z4.h`. After the removal of near-duplicate pairs, 23 defined `CLOCK_SETUP 1` and 25 did not.

This result is useful context, but it is not a random or complete sample. GitHub search had a rate limit. The semester of each repository is an inference from its creation and push dates. Some repositories are possibly missing. Thus the cohort percentages are descriptive evidence, not a representative survey.

The conclusion that the evidence supports best is narrower. The remaining files in this project's own history strongly suggest that the Keil build used the reset clocks. The final RTE directory is missing. Thus the evidence cannot fully exclude the 48 MHz alternative.
