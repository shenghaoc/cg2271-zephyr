# Drivability simulation

`tests/drive` measures how hard the RC car is to drive through the phone
app.  The real firmware (`src/main.c`) is the only non-model part of the
loop: it runs on `native_sim`, with the emulated UART1, GPIO and fake PWM
timers from `boards/native_sim.overlay`, and a person following a course
is modelled around it in plain C threads.

The question is not "does the firmware work" (that is `tests/app`) but
"how often does a reasonably careful human driver get the car round the
maze, and what breaks when the link is slow, the driver reacts late, or a
byte is lost".  The courses and numbers below are deliberately simple
stand-ins, **not measurements of the original home course**.

The simulation is reproducible from a seed and writes one CSV line per run,
plus an optional trajectory CSV.  `scripts/drive_sweep.py` runs the full
matrix in parallel against the built binaries; `scripts/plot_drive.py`
turns the CSVs into finish-rate and wall-hit plots and trajectory plots.

## The loop

```
human model (pure pursuit, delayed pose, thumb noise)
        |  bytes (packets)
        v
Bluetooth link model (delay + jitter + per-byte drop, 9600-baud pacing)
        |  uart_emul_put_rx_data()
        v
uart1 (emulated) -> src/main.c -> wheel_control_thread -> fake PWM
                                                           |
                        signed left/right duty             v
        human pose history <- car model (5 ms fixed step, motor lag)
        (a sample every 5 ms; the human reads one reaction_ms old)
```

Threads in the test process: the firmware's own threads, the car model,
the human model and the link model.  The ztest thread starts the scenario
and waits for it to end.  Simulated time is `k_uptime_get()`; native_sim
advances it as fast as the host allows.

The firmware's green LED thread is suspended at boot for the same reason
as in `tests/app`: when the car is stopped that thread loops without
sleeping, and native_sim only advances simulated time when the CPU
idles.  LEDs do not affect motion.

## Car model

At each 5 ms step the model reads the last fake-PWM pulse/period for the
eight motor channels and reduces them to one signed duty per side:

| side | forward channels | reverse channels |
| --- | --- | --- |
| left | TPM2_CH1, TPM0_CH0 | TPM2_CH0, TPM0_CH4 |
| right | TPM0_CH3, TPM0_CH1 | TPM0_CH2, TPM0_CH5 |

The duty is averaged over the two channels of a direction and the reverse
direction is subtracted, so `signed_duty` is in -0.63 .. +0.63 (the
firmware maps a slider value to `|v - 128| / 2` percent).  The target wheel
speed is `signed_duty * DRIVE_MAX_SPEED_MPS`; a first-order lag
(`DRIVE_MOTOR_TAU_MS`) gives the actual wheel speeds.  The body pose is
then integrated with ordinary kinematic skid-steer:

```
v     = (v_left + v_right) / 2
omega = (v_right - v_left) / DRIVE_TRACK_WIDTH_M
theta += omega * dt
x     += v * cos(theta) * dt
y     += v * sin(theta) * dt
```

The footprint is an oriented rectangle (`DRIVE_CAR_LENGTH_M` *
`DRIVE_CAR_WIDTH_M`) centred on the pose.  A run **ends at the first wall
contact**: `wall_hits` is 0 or 1 and a hit is recorded as a failed attempt.
The alternative (inventing a bounce or letting the car pass through walls)
would be an arbitrary second dynamics model.

A run also finishes when the follower's path progress is within
`DRIVE_FINISH_PROGRESS_MARGIN_M` (0.30 m) of the end of the waypoint
path.  This is independent of the reaction delay and stops an overshoot
into the end wall counting as a wall hit.  If neither happens before
`max_time_ms`, the run times out with `finished=no` and
`wall_hits=0`.

## Courses

Each course is a list of line-segment walls plus a waypoint path.  "Up" is
+y; heading 0 is +x.  All lengths are metres.  They are simplified
stand-ins for the home course, not measured copies of it.

| id | name | geometry | path length |
| --- | --- | --- | --- |
| a | `straight` | 3.5 x 0.8 m corridor, look-ahead path down the centre | 3.0 m |
| b | `turn90` | 0.8 m wide L-shaped corridor; the centreline corner is a 0.4 m radius quarter circle, then a vertical leg | 3.18 m |
| c | `slalom` | 3.85 x 1.9 m arena, three 0.15 m square posts at (0.85, 0.25), (1.65, -0.25), (2.45, 0.25); weave out below/above/below, turn at the far end, return along the upper lane | 8.54 m |
| d | `uturn` | 3.25 x 1.7 m arena with a 0.6 x 0.5 m block at x 1.35..1.95; pass above it, U-turn around its far end and return below | 6.48 m |

Collision is tested against the wall segments only (the car footprint is
not allowed to touch one); the obstacle blocks are four wall segments.
The path is used both by the human model and for the path-error metric
(distance from the car centre to the nearest point of the full path).

## Human model

The human knows the course path.  Every `update_ms` (default
100 ms, passed at run time) the model:

1. reads the pose the driver saw `reaction_ms` ago from a
   history sampled every 5 ms;
2. projects that pose onto the path in a forward window and advances a
   monotonic `progress` value;
3. takes a pure-pursuit target `DRIVE_LOOKAHEAD_M` ahead along the path
   (`kappa = 2 sin(alpha) / d`, where `alpha` is the bearing error to the
   target);
4. converts the curvature into a normalised throttle command
   `DRIVE_CRUISE_COMMAND` and a differential turn command (through the
   track width);
5. turns those into the UI the variant uses, adds slider quantisation and
   per-thumb Gaussian noise (`thumb_noise`, default sigma 3 slider
   counts), clamps to 2..255 and sends the packet.

A slider command `c` in -1..1 becomes the byte
`round(clamp(128 + 126 * c + noise, 2, 255))`, i.e. the app's 2..255 slider
range around 128.  The firmware then applies its own dead zone and duty
formula unchanged.  The driver starts
`DRIVE_START_AFTER_CONNECT_MS` (100 ms) after the 4 s connect chime; the
connect code itself goes through the same delayed/dropping link.

The models of the three UI variants are in the next section.  Variant A
has the phone app's first-touch bug: both `leftValue`/`rightValue` start at
0 while the slider shows 128.  The model keeps each slider's "touched"
flag; the first slider touched is sent with the other side still 0, and
the second slider is touched at the next update.  Which slider is touched
first is drawn from a separate seeded RNG stream (the default seed fixes
it for the whole sweep).

## UI variants and packet decoding

`Kconfig.protocol` defines the choice `CAR_PROTOCOL`; it is sourced by
the firmware's root `Kconfig` and by `tests/drive/Kconfig`.  The default is
always variant A.  Connect (`x = 0`) and finish (`x = 1`) are decoded before
the variant choice in every mode.

| variant | UI | on the wire | firmware decode | human model |
| --- | --- | --- | --- | --- |
| A | twin sliders | two bytes `[left, right]` | original decoder, unchanged | mental mix `left = v + turn`, `right = v - turn`; per-thumb noise; first-touch bug |
| B | self-centring joystick | two bytes `[throttle, turn]` | mix `left = 128 + (tx-128) + (ty-128)`, `right = 128 + (tx-128) - (ty-128)`, clamp 2..255, then the twin-slider stage; `128,128` = stop | no mental mixing: send v and turn separately; per-axis noise; joystick starts centred (no first-touch bug); a zero/released command sends `128,128` |
| C | discrete buttons | **one byte per command**: 0 connect, 1 finish, 2 forward, 3 back, 4 left, 5 right, 6 stop; unknown codes stop | no byte pairing; forward/back use `CONFIG_CAR_PROTOCOL_BUTTON_DUTY_PERCENT` (30 %), left/right are steering arcs with the wheels at duty ± `CONFIG_CAR_PROTOCOL_BUTTON_TURN_DELTA_PERCENT` (5 %) | bang-bang: press left/right while the bearing to the look-ahead point exceeds `DRIVE_BUTTON_TURN_RAD`, else forward; stop near the end |

For B the throttle axis never uses 0/1 because slider values are clamped to
2..255, so the connect/finish codes cannot collide with a driving command.
B's self-centring is a command-level model: an initial/zero joystick value
is 128 in each axis, which is stop.  The path follower always holds a
non-zero command while it is driving, so there is no mid-run release in
these runs.

For C the left/right buttons are arcs rather than spin-in-place turns.
The one-byte protocol has no byte-pair state, so `swapped_ms` is always 0
for C.  The path follower never asks for reverse on these courses, so the
back command is implemented and decoded but not used by the C driver in
this sweep.

The firmware side of the choice lives in `src/main.c`; for variant A its
decoder is byte-for-byte the original logic moved into
`apply_twin_slider_command()`, and the existing `tests/app` suite is the
proof that its PWM output did not change.  `tests/app` still builds with
the default (A) path.

## Bluetooth link

Each packet from the phone gets a delay of
`bt_delay_ms + U(0, bt_jitter_ms)` and its bytes are independently dropped
with probability `p_drop / 1000`.  All of those are run-time parameters.
Drop decisions and jitter are drawn when the packet is queued, so the RNG
stream does not depend on thread scheduling.

Bytes are fed to `uart_emul_put_rx_data()` one at a time.  A byte occupies
at least 2 ms (`10 bits / 9600 baud = 1.042 ms`, rounded up to the 1 ms
system tick); that is below the real 9600-baud ceiling, never above it.
The firmware's `has_prev` byte pairing has no resynchronisation: after an
odd number of dropped bytes the receiver pairs `(y, x)` of neighbouring
packets instead of `(x, y)`.  `swapped_ms` is the simulated time during
which the number of dropped bytes is odd, i.e. the pairing phase is
shifted; it ends only when another drop restores the phase or the run
ends.  A wall hit ends the run like any other.

## Assumptions

Every number below is an **assumption, not a measurement** of the car or
of a person.  They live in `tests/drive/src/drive_assumptions.h` and in
`tests/drive/src/drive_config.c` (run-time defaults);
`Kconfig.protocol` only holds the compiled-in protocol choice and button
duty.  This table is the full list.  Change them there and record why.

| constant | value | why this simple value |
| --- | --- | --- |
| `DRIVE_STEP_MS` | 5 ms | short against the 150 ms motor lag; integer number of 1 ms ticks |
| `DRIVE_CAR_LENGTH_M`, `DRIVE_CAR_WIDTH_M` | 0.22, 0.16 m | small two-wheel-plus-caster RC car |
| `DRIVE_TRACK_WIDTH_M` | 0.14 m | effective left/right wheel separation |
| `DRIVE_MAX_SPEED_MPS` | 0.90 m/s at 100 % duty | so the firmware's 63 % maximum is about 0.57 m/s |
| `DRIVE_MOTOR_TAU_MS` | 150 ms | first-order motor + drivetrain lag |
| `DRIVE_LOOKAHEAD_M` | 0.45 m | pure-pursuit look-ahead for a careful driver |
| `DRIVE_CRUISE_COMMAND` | 0.62 | normalised speed command, about 0.35 m/s before turning losses |
| `DRIVE_SLIDER_SPAN` | 126 counts | 128 plus/minus 126 is the app's 2..255 range |
| `DRIVE_FINISH_PROGRESS_MARGIN_M` | 0.30 m | finish when the follower is this close to the path end |
| `DRIVE_CONNECT_CHIME_MS` | 4000 ms | the length of `src/main.c`'s connect tone/flash sequence |
| `DRIVE_START_AFTER_CONNECT_MS` | 100 ms | a person starts driving shortly after the chime |
| `DRIVE_HISTORY_SAMPLES` | 400 samples | 2 s of 5 ms poses, enough for the largest reaction time |
| `DRIVE_UART_BAUD`, `DRIVE_UART_BITS_PER_BYTE` | 9600, 10 | 8N1 link; 1.042 ms/byte, rounded up to 2 ms |
| `DRIVE_BUTTON_TURN_RAD` | 0.20 rad | the bearing error above which the button driver turns |
| `CAR_PROTOCOL_BUTTON_DUTY_PERCENT` | 30 % | assumption for variant C's forward/back duty |
| `CAR_PROTOCOL_BUTTON_TURN_DELTA_PERCENT` | 5 % | assumption for variant C's arc steering |
| `reaction_ms` | 250 ms default | swept 150/250/400 ms |
| `bt_delay_ms` | 0 ms default | swept 0/50/100/200/400 ms |
| `bt_jitter_ms` | 0 ms default | modelled but held at 0 in this sweep |
| `p_drop` | 0 per mille default | swept 0 and 5 per mille per byte |
| `thumb_noise` | 3 slider counts | 1 sigma Gaussian noise per thumb |
| `update_ms` | 100 ms | minimum time between slider packets |
| `max_time_ms` | 50000 ms | a run that has not finished or hit a wall by then times out |
| `seed` | 1 | seed for all model RNG streams |

Known simplifications / things left out on purpose:

- No wheel slip, caster drag, battery sag, motor dead-band inside the
  first-order lag, or collision dynamics beyond ending the run.
- The human knows the path and follows it with pure pursuit; there is no
  learning, no looking at the car, and no strategy beyond that.
- Pose is the only delayed signal.  The human does not see the paddles or
  the phone's current slider position; the first-touch bug and the update
  interval are the only app-side effects.
- The courses are hand-drawn stand-ins, not measured copies of the home
  maze; walls are zero-thickness line segments.
- One seed is used per sweep point (all four courses in a cell share the
  same drop positions).  Results are deterministic, but they are not a
  multi-seed statistical confidence interval.

## Randomness

`native_sim` has a seedable entropy device, but it is a single global
device seeded from the `--seed` command line and shared with anything
else in Zephyr; a scenario seed is a run-time `--testargs` value.  The
model therefore uses xoshiro256** with a SplitMix64 seed expander and
separate streams for the human noise (1), the link (2) and the first-touch
order (3), all derived from the run-time `seed`.  It is plain C, no
dependency.

## Running the sweep

A single run is a normal ztest binary with the scenario values after
`--testargs`, for example:

```sh
build/native_sim/zephyr/zephyr.exe --testargs \
  course=slalom reaction_ms=250 bt_delay_ms=100 p_drop=5 seed=1
```

The keys are `course` (`straight`, `turn90`, `slalom`, `uturn`),
`reaction_ms`, `bt_delay_ms`, `bt_jitter_ms`, `p_drop` (per mille),
`thumb_noise`, `update_ms`, `seed`, `max_time_ms` and `trajectory` (0 or
1).  An omitted key keeps the default in `drive_config.c`; an unknown key
or an out-of-range value prints a clear error and makes the ztest process
exit non-zero.  Every run is its own process, so the firmware boots fresh.

The workflow (`.github/workflows/build.yml`) triggers on `pull_request`
and `workflow_dispatch`, and on `push` only to `main`, so a PR push runs
once.  Its ordinary `zephyr` job builds `frdm_kl25z` and runs
`twister -T tests -p native_sim --integration`: that is `tests/app` plus
one default scenario per UI variant (`cg2271.drive.default.a/b/c`), at the
default run-time values (straight corridor, reaction 250 ms, zero
Bluetooth delay, no byte loss, which is the must-hold check).  Its
`drivability-sweep` job runs only on `workflow_dispatch` or when a PR
changes `tests/drive/**`, `src/**`, `Kconfig*` or
`scripts/drive_sweep.py`.  It builds the three variant binaries with
`twister --build-only`, runs `scripts/drive_sweep.py` with their
`zephyr.exe` paths, renders the plots with `scripts/plot_drive.py` and
uploads the CSVs, trajectories and PNGs as the `drivability-sweep`
artifact.

### On macOS: Docker or OrbStack

`native_sim` is a POSIX-architecture target and builds only on Linux, so
on macOS run the commands in the official Zephyr CI image
(`ghcr.io/zephyrproject-rtos/ci:v0.29.4`, the image upstream Zephyr
v4.5.1 CI uses).  It already contains SDK 1.0.1 in
`/opt/toolchains/zephyr-sdk-1.0.1`, gcc-multilib, QEMU and twister's
Python dependencies.  On Apple Silicon run it as an x86_64 container and
use the 64-bit host target `native_sim/native/64`: Rosetta cannot execute
the 32-bit `native_sim` binary.  `tests/drive` allows both platforms and
its CMakeLists adds the app's board overlay for the qualified target.

```sh
docker run --rm -it --platform linux/amd64 \
  -v "$PWD":/work -w /work \
  -v drive-zephyr-ws:/opt/zephyrproject \
  ghcr.io/zephyrproject-rtos/ci:v0.29.4 bash
# (OrbStack's Docker-compatible CLI accepts the same flags.)

# inside the container:
git config --global --add safe.directory '*'
git clone --depth 1 --branch v4.5.1 \
  https://github.com/zephyrproject-rtos/zephyr /opt/zephyrproject/zephyr
cd /opt/zephyrproject
west init -l zephyr
west config manifest.project-filter -- '-.*,+cmsis,+cmsis_6,+hal_nxp,+hal_nordic'
west update --narrow -o=--depth=1
export ZEPHYR_WORKSPACE=/opt/zephyrproject
export ZEPHYR_BASE=$ZEPHYR_WORKSPACE/zephyr
export ZEPHYR_SDK_INSTALL_DIR=/opt/toolchains/zephyr-sdk-1.0.1
python3 -m pip install -q numpy matplotlib
cd /work

# the three default scenarios:
"$ZEPHYR_BASE/scripts/twister" -T tests/drive -p native_sim/native/64
# the full sweep:
"$ZEPHYR_BASE/scripts/twister" -T tests/drive -p native_sim/native/64 \
  --build-only -O twister-out/drive-build --inline-logs
a=$(find twister-out/drive-build -path '*cg2271.drive.default.a*' -name zephyr.exe | head -n 1)
b=$(find twister-out/drive-build -path '*cg2271.drive.default.b*' -name zephyr.exe | head -n 1)
c=$(find twister-out/drive-build -path '*cg2271.drive.default.c*' -name zephyr.exe | head -n 1)
python3 scripts/drive_sweep.py --out-dir drivability-results "$a" "$b" "$c"
```

The named volume keeps the v4.5.1 west workspace (and its narrow update)
between containers; the SDK comes with the image.  `drive_sweep.py` takes
the `zephyr.exe` paths in A, B, C order, runs the 360 matrix runs plus the
12 trajectory runs in a process pool (`--jobs N`; default CPU count) and
writes `drive-sweep.csv` and `drive-trajectories.csv`; pass
`--no-trajectories` to skip the trajectory runs.

On an x86_64 Linux host (including CI) use the 32-bit target and the
normal test command:

```sh
"$ZEPHYR_BASE/scripts/twister" -T tests -p native_sim --integration
west build -p -b frdm_kl25z -d build/frdm_kl25z .
"$ZEPHYR_BASE/scripts/twister" -T tests/drive -p native_sim \
  --build-only -O twister-out/drive-build --inline-logs
# find the three cg2271.drive.default.a/b/c zephyr.exe paths as above, then
python3 scripts/drive_sweep.py --out-dir drivability-results "$a" "$b" "$c"
```

`scripts/plot_drive.py` reads only the CSV lines.  It needs numpy and
matplotlib (no other third-party package): `finish-rate.png` and
`wall-hits.png` are laid out with one row per UI variant, one column per
drop probability, x = Bluetooth delay and one line per reaction time;
`trajectories.png` is the chosen trajectory run (the `--traj-*` filters
select it; with no filter all groups in the trajectory CSV are drawn).
The regular `tests/app` suite can be run with
`twister -T tests/app -p native_sim` on the same 32-bit workspace — it is
the proof that variant A's PWM stream is unchanged.

To build the firmware alone for the real board, use the root Kconfig
choice, e.g.:

```sh
west build -b frdm_kl25z . -- -DEXTRA_CONF_FILE=joystick.conf
# where joystick.conf contains: CONFIG_CAR_PROTOCOL_JOYSTICK=y
```

## Results from the new sweep

The numbers below are from the new process-pool sweep in the
ci:v0.29.4 container (2026-12-21).  `sweep.csv` is the full 360-run grid
and reproduces the previous Twister CI artifact
([run 50694335304](https://github.com/shenghaoc/cg2271-zephyr/actions/runs/50694335304),
PR #7 head `d32c586`) exactly: all 360 rows are identical, only the row
order differs.  It is 3 UI variants × 4 courses × 3 reaction times × 5
Bluetooth delays × 2 drop probabilities, all with seed 1, jitter 0, thumb
noise 3 and update interval 100 ms.  "Finished" counts are out of the four
courses in each cell.

### Overall

| variant | p_drop (per mille) | finished | mean wall hits/run | mean path error | mean swapped time | mean lap time (finished) |
|---|---:|---:|---:|---:|---:|---:|
| A twin sliders | 0 | 54/60 | 0.10 | 41.4 mm | 0 ms | 15.4 s |
| A twin sliders | 5 | 0/60 | 1.00 | 58.8 mm | 1758 ms | - |
| B joystick | 0 | 55/60 | 0.08 | 21.0 mm | 0 ms | 14.8 s |
| B joystick | 5 | 5/60 | 0.92 | 55.4 mm | 5939 ms | 36.7 s |
| C buttons | 0 | 43/60 | 0.28 | 19.6 mm | 0 ms | 14.7 s |
| C buttons | 5 | 43/60 | 0.28 | 19.6 mm | 0 ms | 14.7 s |

### Finish counts, p_drop = 0 per mille

| variant | reaction | 0 ms | 50 ms | 100 ms | 200 ms | 400 ms |
|---|---:|---:|---:|---:|---:|---:|
| A twin sliders | 150 ms | 4/4 | 4/4 | 4/4 | 4/4 | 4/4 |
| A twin sliders | 250 ms | 4/4 | 4/4 | 4/4 | 4/4 | 2/4 |
| A twin sliders | 400 ms | 4/4 | 4/4 | 4/4 | 4/4 | 0/4 |
| B joystick | 150 ms | 4/4 | 4/4 | 4/4 | 4/4 | 4/4 |
| B joystick | 250 ms | 4/4 | 4/4 | 4/4 | 4/4 | 2/4 |
| B joystick | 400 ms | 4/4 | 4/4 | 4/4 | 4/4 | 1/4 |
| C buttons | 150 ms | 3/4 | 3/4 | 3/4 | 3/4 | 3/4 |
| C buttons | 250 ms | 3/4 | 3/4 | 3/4 | 3/4 | 2/4 |
| C buttons | 400 ms | 3/4 | 3/4 | 3/4 | 3/4 | 2/4 |

### Finish counts, p_drop = 5 per mille

| variant | reaction | 0 ms | 50 ms | 100 ms | 200 ms | 400 ms |
|---|---:|---:|---:|---:|---:|---:|
| A twin sliders | 150 ms | 0/4 | 0/4 | 0/4 | 0/4 | 0/4 |
| A twin sliders | 250 ms | 0/4 | 0/4 | 0/4 | 0/4 | 0/4 |
| A twin sliders | 400 ms | 0/4 | 0/4 | 0/4 | 0/4 | 0/4 |
| B joystick | 150 ms | 2/4 | 1/4 | 0/4 | 1/4 | 0/4 |
| B joystick | 250 ms | 0/4 | 0/4 | 1/4 | 0/4 | 0/4 |
| B joystick | 400 ms | 0/4 | 0/4 | 0/4 | 0/4 | 0/4 |
| C buttons | 150 ms | 3/4 | 3/4 | 3/4 | 3/4 | 3/4 |
| C buttons | 250 ms | 3/4 | 3/4 | 3/4 | 3/4 | 2/4 |
| C buttons | 400 ms | 3/4 | 3/4 | 3/4 | 3/4 | 2/4 |

### What stands out

- **Lossless runs:** A finishes 54/60, B 55/60 and C 43/60.  A and
  B are perfect up to 200 ms Bluetooth delay for all reaction times and
  only start failing in the top-right corner: reaction 250 ms + delay
  400 ms leaves 2/4 for both, reaction 400 ms + delay 400 ms leaves 0/4
  for A and 1/4 for B.  C never finishes the slalom course (0/15 runs)
  and loses the other three at the highest delay only, so its 43/60 is
  a control-difficulty result rather than a link result.  That 0/15
  slalom result likely comes from the modelled bang-bang button driver
  with its fixed 5 % steering arc, not from the buttons themselves.
- **A byte drop is fatal for the paired protocols.**  At 5 per mille
  per byte A finishes 0/60 and B 5/60; the mean time with shifted byte
  pairing is 1758 ms for A and 5939 ms for B.  Once `has_prev` shifts,
  the firmware pairs the right byte of one packet with the left byte of
  the next (no resync), the car turns the wrong way and hits a wall.
  C's one-byte command protocol has no pairing phase to shift:
  `swapped_ms` is always 0 and its finish count is unchanged at 43/60.
- **First-touch bug and mixing show up in path error.**  At the default
  point (reaction 250 ms, delay 0, drop 0) A's mean path error per
  course is 23, 26, 16 and 15 mm; B is 7, 7, 12 and 9 mm; C is 0, 13,
  31 and 21 mm (C fails the slalom).  The A startup reverse burst
  from touching one slider with the other still 0 is the main reason.
  Mean lap times among finishers are close (A 15.4 s, B 14.8 s,
  C 14.7 s).
- **All failures were wall contacts, none were timeouts**; every run
  ended by finishing or by touching a wall before the 50 s timeout.

### Default runs (variant A, reaction 250 ms, delay 0, drop 0)

| course | finished | lap time | mean path error | max path error |
|---|---:|---:|---:|---:|
| straight | yes | 8500 ms | 23 mm | 140 mm |
| turn90 | yes | 9000 ms | 26 mm | 140 mm |
| slalom | yes | 23900 ms | 16 mm | 146 mm |
| uturn | yes | 18500 ms | 15 mm | 124 mm |

![Finish rate: 3 variants x 2 drop probabilities, lines per reaction time](drivability/finish-rate.png)

![Mean wall hits per run](drivability/wall-hits.png)

Trajectories for the chosen run (reaction 250 ms, Bluetooth 100 ms,
drop 0) in the same three variants:

![Variant A trajectories](drivability/trajectories-A.png)

![Variant B trajectories](drivability/trajectories-B.png)

![Variant C trajectories](drivability/trajectories-C.png)


## Change the model

- Scenario parameters: run-time `--testargs` keys, parsed in
  `tests/drive/src/drive_config.c`; their defaults are in
  `tests/drive/src/drive_assumptions.h`.  `tests/drive/testcase.yaml` only
  picks the compiled-in protocol per variant.
- Physical constants and UI assumptions:
  `tests/drive/src/drive_assumptions.h`, `Kconfig.protocol`.
- Courses: `tests/drive/src/drive_courses.c` (remember to mirror the wall
  and path coordinates in `COURSES` in `scripts/plot_drive.py` for the
  trajectory drawing).
- Decoders: `src/main.c` behind `CONFIG_CAR_PROTOCOL_*`; variant A must
  stay the default and `tests/app` must keep passing.
