# Testbed: monitor everything, move a servo by hand

A second firmware for the hand's Teensy, beside del2 (`../src/main.c`), plus a terminal UI on the
PC. It is for trying the hardware: it shows every reading (servos, hall sensor, microphone and
voice network, display link, EMG input, the Teensy itself) and moves a servo **only when told**:
to a target you set, either by the servo's own position control or by del2's control law
(lib/handctl), or with a raw duty. No autostart, no homing, no inputs acting on the hand.

```bash
make testbed-upload              # flash the testbed (= make APP=testbed/testbed.c upload)
python3 testbed/testbed.py       # the TUI (finds the Teensy by USB VID 16C0)
python3 testbed/testbed.py --sim # the TUI against a simulated Teensy (testbed/sim.py), no hardware
make upload                      # back to del2
```

If `make testbed-upload` stops at "Waiting for Teensy device", the reboot into the bootloader
didn't happen: run `~/.platformio/packages/tool-teensy/teensy_reboot -s` (or press the Teensy's
button); the loader then flashes it. "error writing to Teensy" right after the reboot is the known
first-write failure: run the upload again.

Files: `testbed.c` (the firmware, built from the same drivers and libraries as del2: `make
APP=testbed/testbed.c`, in `build/testbed/`), `testbed.py` (the TUI: Python 3.10, curses and
pyserial only), `sim.py` (a simulated Teensy speaking the same protocol on a pseudo-terminal), this
README (which is also the protocol: the firmware, the TUI and the simulator follow it).

## Frame and units

- **Position:** per servo, degrees; **+ = the servo's position count rises**. `pos = (unwrapped −
  zero) × 360 / 4096`, where `unwrapped` is the servo's position (register 56) unwrapped across
  turns by the shortest step (as del2's `read_feedback()`), and `zero` (counts) is 0 at boot, so
  positions start as the servo's own count. `zero` makes "here" 0.
- **Duty:** ‰ (or % in commands), **+ drives toward + position**. Register 44 gets the negative
  (verified on the hand: a positive native duty lowers the count; del2's `duty_sign` −1).
- **Current:** mA = register 69 × 6.5 (supply current, magnitude only: ARCHITECTURE.md §2).

## Control modes (`ctl`), per servo

| ctl | Name | What drives the servo | Target |
| --- | --- | --- | --- |
| 0 | `free` | nothing: torque off, position mode (register 33 = 0) | ignored |
| 1 | `pos` | the servo's own position controller (mode 0, torque on); the goal (register 42, sign-magnitude) is written with acceleration (41) and speed (46) from the `accel` and `speed` settings | goal |
| 2 | `duty` | open loop: PWM mode (register 33 = 2), the commanded duty, clamped to ±`duty_limit` | ignored |
| 3 | `imp` | del2's law: PWM mode, lib/handctl `hc_move()` / `hc_step()` (impedance + current loop), not homed (no walls), `theta = pos` in rad | goal of the ramp |

- Entering `pos`: as del2's `own_hold()`: duty 0, goal = here (native), mode 0, torque on, goal
  again (a goal written in another state can be ignored). Target = here.
- Entering `duty` / `imp`: as del2's `activate()`: register 44 = 0, mode 2, torque on, duty 0;
  `imp` then `hc_activate()` (holds here). Target = here.
- `free`: as del2's `free_servo()`: `hc_off()`, duty 0, register 44 = 0, torque off, mode 0.
- **Torque on only on a command** (`pos`, `imp`, `duty`), and only if that servo reads **≥ 6.0 V**
  (register 62 ≥ 60); else `# M<id>: no servo power (4.3 V)`. With only the Teensy's USB, the
  servos wake at ~4.3 V.
- `imp` with lib/handctl's defaults (`hc_default_params()`), except **`tension` −1.2 N·m** (the
  torque is clamped to [tension, k·i_max]: del2's positive default could only pull one way).
- Targets in `imp` are passed as `hc_move(a, P, target_deg × π/180)`; a wave calls `hc_move()`
  with the new target every cycle (`hc_track()` needs a homed servo). The ramp then follows at
  `speed` (move_speed) and `accel`.
- In `pos`, the native goal is `native + round(target_counts − (unwrapped − zero))` where
  `target_counts = target × 4096 / 360` — i.e. the step from where the servo is now, in the
  servo's own frame (its multi-turn count drifts; ours is unwrapped). Refused if outside ±30000.
  Speed register = `speed` in counts/s (1..32767); acceleration register = `accel` in 100
  counts/s² (1..254).
- **Protections** (as del2): 5 failed reads in a row → the servo is offline (state free, duty 0;
  reconnect tried every 1 s); handctl's runaway event in `imp` (faster than `runaway_speed` for
  `runaway_time`) → the servo's own hold here (`pos`); torque enable read back 0 while ctl ≠ free →
  the servo released itself (overcurrent/overload alarm, or lost power) → state free.

## Firmware structure (`testbed.c`)

The same execution model as del2 (ARCHITECTURE.md §5.2), in one file, in the user's style (short
plain C, comments only where they explain): drivers from `../src`, libraries from `../lib`.

- `main()`: `servo_bus_init()`, a zero-duty SYNC_WRITE broadcast to IDs 1-3 first thing, then
  setup and `for (;;) loop()`. `on_bootloader()` sends zero duty twice (as del2).
- **Control interrupt** (`control_timer_start`, 500 Hz, PRIO_CONTROL), per cycle:
  1. READ registers 56..70 (15 bytes) of each servo not offline (position, speed, load, voltage,
     temperature, status 65, moving 66, current 69). A failure counts; 5 in a row → offline.
  2. Waves: target = center + amp × shape(phase) for servos with a wave (pos, imp).
  3. pos: if the goal is due (the target changed) and at least 5 cycles since the last goal write,
     write it. imp: `hc_step()` → duty. duty: the commanded duty.
  4. One SYNC_WRITE of register 44 to the servos in duty/imp (native duty = −duty).
  5. Runaway events → own hold. A note for `loop()` to report.
  6. Every 10th cycle, the next online servo in turn: READ 33..49 (17 bytes: mode, ..., torque
     enable 40, acceleration 41, goal 42, register 44, speed 46, torque limit 48). Torque enable 0
     while ctl ≠ free → released (note).
  7. EMG: `adc_read(ADC_PIN38)` (pin 38, A14): sum, count, min, max for the next S line.
  8. The L ring (`log n`), cycle-time statistics (average and max per S line, overruns).
  Never in the interrupt: printing, I2C, flash, the voice network.
- **`loop()`**: watchdog feeding (as del2: loop feeds while the interrupt ran in the last 50 ms,
  the interrupt feeds while loop ran in the last 1 s; WDOG 100 ms); USB commands (each inside
  `control_lock()`); the interrupt's notes → `#` lines; the connect banner; reconnecting offline
  servos (one per pass, every 1 s); the hall sensor (100 Hz); the microphone and voice network
  (as del2's `listen()`/`infer()`, but the words act on nothing); the LED (on while the wake
  word's window is open, blinks after a command); the display; the telemetry lines; the L ring;
  a frame dump in progress.
- **Output never blocks** (as del2's `send()`): a line that doesn't fit in the USB buffers is
  dropped and counted; nothing is sent while no program has the port open (DTR).
- **Connect** (as del2's `connect()`): response level (8); a servo found in PWM mode gets duty 0
  and its own hold (ctl pos); `SERVO_SETTINGS` checked (written if they differ, lock 1 after);
  torque limit (48) = 1000; registers 0..39 read once (the R line); then ctl = pos if its torque is
  on (holding by itself), else free. `# M<id> online (8.3 V, 28 C), <ctl>`.
- **Chip temperature:** TEMPMON with the OCOTP calibration (`HW_OCOTP_ANA1`, as the Teensy core's
  `tempmon.c`; enable the OCOTP clock gate first), read without waiting.
- **Hall:** TMAG5273 on I2C bus 4 (with the display), address 0x35: `hi_tmag_init()` (lib/handin),
  then T_CONFIG (0x07) = 0x01 (temperature channel on); every 10 ms one read of 0x10..0x17 (T, X,
  Y, Z, each 16-bit two's complement, MSB first); mT = raw × `tmag.mt_per_lsb`, °C = 25 + (T −
  17508) / 60.1. 5 failed reads in a row → not found; init retried every 2 s.
- **Voice:** del2's pipeline (`kws_push48k` on (L + R) / 32768, `kws_push16k`, a network run every
  8 frames, `kws_detect`, `kws_wake_step`), threshold `voice_threshold`. Levels per block for the A
  line: RMS of L and of R, peak of both.
- **Display:** the testbed draws its own screen (rotation 1, 250 × 122, the del2 link: 50 chunk
  packets + a show packet to the ESP32 at 0x42 on bus 4, one packet every 4 ms, 2 retries on NACK,
  none on error 4). Content `live` (default; a frame every 2 s): a bar "BRAZO TESTBED" + uptime;
  a row per servo: "M1 IMP", the position in FreeSansBold9pt7b, "> target", volts; a footer with
  |B| and the last heard word. `pattern`: border, filled corner squares labelled TL TR BL BR, a
  40 × 40 checkerboard, "TESTBED PATTERN #<frame>", "UP ^" at the top: sent once when chosen (and
  on `disp now`). `off`: no frames. The first frame, `disp full`, and every 60th are full
  refreshes.

## Commands (PC → testbed)

One per line (≤ 159 characters, lower-cased, ≤ 6 words). `[s]` = `1`, `2`, `3` or `all`; omitted
= all. `<s>` is required (`1`, `2`, `3`, `all`). Every command answers one line `OK <cmd> ...` or
`ERR <cmd>: <why>`; per-servo refusals come first as `# M<id>: <why>` (OK if at least one servo
accepted, as del2's `each()`).

| Command | What |
| --- | --- |
| `free [s]` | torque off |
| `pos [s]` | the servo's own position control, holding here |
| `imp [s]` | del2's law (PWM mode), holding here |
| `duty <s> <percent>` | open loop, −100..100 (outside: ERR; inside, clamped to `duty_limit`); enters duty mode if needed |
| `go <s> <deg>` | target (pos or imp; stops a wave). Free or duty: refused |
| `by <s> <deg>` | target += deg (during a wave: its center) |
| `stop [s]` | waves off; pos: target = here; imp: `hc_hold()` (target = where the ramp is); duty: → pos (own hold here) |
| `zero [s]` | here is 0; the target moves with it (the physical target stays) |
| `wave <s> <sine\|square\|triangle> <amp deg> <period s>` | the target oscillates around the present target (pos or imp; amp 0..720, period 0.2..60) |
| `wave <s> off` | back to the center |
| `set <name> <value>`, `get [name]` | settings below (P lines) |
| `log <n>` | an L line every n control cycles (0 off) |
| `voice on\|off` | the voice network (the levels go on) |
| `disp live\|pattern\|off` | screen content |
| `disp now`, `disp full` | a frame now (ERR with content off); the next frame a full refresh |
| `frame` | dump the last frame shown (its show packet acknowledged; F lines). If a new frame is shown meanwhile, the dump starts over with it |
| `reg <s> <first> [count]` | read registers (one servo, count 1..64, default 1): `# M1 reg 56+15: 0A 0B ...` (hex) |
| `hall` | look for the hall sensor again |
| `info` | the connect report again (R and P lines, a `#` summary) |
| `help` | the commands |

## Settings (`set` / `get`; not saved; `P <name> <value> <unit>`)

| Name | Default | Unit | What |
| --- | --- | --- | --- |
| `speed` | 60 | deg/s | handctl `move_speed`; also pos mode's speed register |
| `accel` | 344 | deg/s² | handctl `accel`; also pos mode's acceleration register |
| `k`, `r`, `ke` | 0.94, 1.87, 1.25 | N·m/A, Ω, V·s/rad | motor model |
| `i_kp`, `i_ki` | 0.1, 10 | | current loop |
| `i_max`, `i_hard` | 1.3, 1.4 | A | current limits (≤ 2.4 / 2.5) |
| `i_min_duty` | 6 | % | |
| `i_lag`, `vel_tau` | 2, 8 | ms | |
| `duty_max` | 95 | % | handctl's duty limit |
| `imp_k`, `imp_b` | 1.5, 0.25 | N·m/rad, N·m·s/rad | impedance |
| `imp_ki`, `imp_i_max` | 3, 0.5 | N·m/(rad·s), N·m | hold integral |
| `imp_deadband` | 1 | deg | |
| `tension` | −1.2 | N·m | lowest torque (−2.5..0.3) |
| `runaway_speed`, `runaway_time` | 200, 50 | deg/s, ms | |
| `duty_limit` | 50 | % | duty mode's limit (1..100) |
| `stream` | 20 | Hz | S/H/A/D lines per second (1..100) |
| `voice_threshold` | 0.7 | | detector threshold (0.3..0.95) |

## Lines (testbed → PC)

Numbers are integers. `<ms>` = milliseconds since reset. `#` lines are messages, any time.

**On connect** (a program opens the port): `# testbed v1 ...` banner, `# last reset: ...` if the
last reset was a fault, the help, an R line per online servo, the P lines, `# ...` summary lines.

**R** — registers 0..39 of a servo as read when it connected (firmware version 0-1, model 3-4, ID
5, baud 6, return delay 7, response level 8, angle limits 9-12, temperature limit 13, voltage
limits 14-15, max torque 16-17, phase 18, unload conditions 19, LED alarm 20, P D I 21-23, min
force 24-25, dead zones 26-27, protection current 28-29, resolution 30, offset 31-32, mode 33,
protective torque 34, protection time 35, overload torque 36, speed P 37, overcurrent time 38,
speed I 39):

```
R <id> <80 hex digits>
```

**S** — every 1/`stream` s:

```
S <ms> <cyc_avg_us> <cyc_max_us> <overruns> <dropped> <chip_c10> <loops_per_s> <emg_avg> <emg_min> <emg_max> <servo1> <servo2> <servo3>
```

cycle average and max over the period; overruns (a period missed) and dropped lines since
reset; the chip's temperature × 10 °C; `loop()` passes per second; the EMG ADC (0..4095) average,
min, max over the period (−1 −1 −1 if none). Each servo is 27 comma-separated fields:

| # | Field | |
| --- | --- | --- |
| 1 | id | |
| 2 | online | 0/1 |
| 3 | ctl | 0 free, 1 pos, 2 duty, 3 imp |
| 4 | pos | deg × 100 |
| 5 | target | deg × 100 |
| 6 | ref | deg × 100: imp the ramp's position (`ax.ref`), pos the target, else pos |
| 7 | vel | deg/s × 10, from register 58 (sign-magnitude, counts/s) |
| 8 | duty | ‰, + toward +; 0 in free/pos |
| 9 | load | register 60 as the servo reports it (bit 10 sign), ‰ |
| 10 | current | mA (register 69 × 6.5) |
| 11 | volts | × 10 (register 62) |
| 12 | temp | °C (63) |
| 13 | status | register 65 (alarm bits: 1 voltage, 2 sensor, 4 temperature, 8 current, 32 overload) |
| 14 | moving | register 66 |
| 15 | torque | register 40; −1 not read yet |
| 16 | mode | register 33; −1 not read yet |
| 17 | goal | register 42, native counts (sign-magnitude decoded) |
| 18 | goal_speed | register 46 |
| 19 | torque_limit | register 48 |
| 20 | hc_mode | imp: lib/handctl's `hc_mode`; −1 otherwise |
| 21 | i_ref | mA (imp, else 0) |
| 22 | i_meas | mA, handctl's motor current (imp, else 0) |
| 23 | tau | mN·m (imp, else 0) |
| 24 | wave | 0 off, 1 sine, 2 square, 3 triangle |
| 25 | reads | successful feedback reads since reset |
| 26 | fails | failed feedback reads since reset |
| 27 | native | register 56 as reported (decoded), counts |

An offline servo still has its group: online 0, the last values.

**H** — hall sensor, with each S line:

```
H <ms> <found> <x_uT> <y_uT> <z_uT> <temp_c10> <reads> <errors> <version>
```

found 0/1; the latest reading in µT; temperature × 10 °C; reads and errors since reset; version =
the part's DEVICE_ID (1 = ±40/80 mT, 2 = ±133/266 mT), 0 unknown.

**A** — microphone and voice, with each S line:

```
A <ms> <rms_l_db10> <rms_r_db10> <peak_db10> <noise_db10> <dropped_blocks> <voice_on> <awake> <cpu_pct10> <infer_us>
```

RMS of the left and right channels and the peak of both over the blocks since the last A line,
dBFS × 10 (−1200 for none or silence); the voice front end's noise floor × 10; audio blocks dropped
since reset; voice on 0/1; the wake word's window, network runs left (0 asleep); voice CPU % × 10;
the last network run µs.

**V** — every network run (160 ms) while voice is on:

```
V <ms> <snr_db10> <detected> <score_permille> <event> <p0> <p1> ... <p19>
```

detected = the class `kws_detect()` returned (−1 none); score ‰; event = `kws_wake_step()`'s (0
none, 1 wake, 2 command, 3 ignored, 4 timeout); the 20 probabilities ‰ in label order: silence,
unknown, zero, one, two, three, four, five, six, seven, eight, nine, computer, open, close, hold,
release, point, rest, stop. Events are also told as `# voice: ...` lines (as del2).

**D** — display link, with each S line:

```
D <ms> <answering> <error> <content> <frame> <ok> <failed> <packets> <pkt_max_us> <since_ms> <busy>
```

answering 1/0 (−1 nothing sent yet); the last Wire error (0 ok, 2/3 NACK, 4 bus stuck/timeout);
content 0 off, 1 live, 2 pattern; the last frame number; frames shown and failed since reset;
packets sent; the longest packet µs; ms since the last frame was shown (−1 never); busy 1 while a
frame is going out.

**L** — every n control cycles (`log n`):

```
L <us> <s1> <s2> <s3>     s = ctl,pos×100,target×100,ref×100,duty‰,mA,i_meas mA
```

**F** — a frame dump (`frame`): 50 lines then an end line:

```
F <frame> <index 0..49> <160 hex digits>
F <frame> end
```

The 4000 bytes are the panel's RAM image: 250 raw rows of 16 bytes, most significant bit first,
1 = black, the first 122 bits of a row visible. The screen as seen (rotation 1, 250 wide × 122
high; the panel is mounted upside down from del2's original rotation 3): pixel (x, y) is raw row x,
raw bit 121 − y, i.e. byte `x × 16 + (121 − y) / 8`, mask `0x80 >> ((121 − y) & 7)`.

## The TUI (`testbed.py`)

`python3 testbed/testbed.py [--port PATH] [--record] [--sim]`. Finds the Teensy by VID 16C0
(pyserial), else `/dev/ttyACM0`; reopens the port if it goes away (flashing, unplugging) and says
so (not a `/dev/pts/*` path: its number goes to the next terminal opened). If the banner says del2
(`# del2 v...`), it says to flash the testbed (`make testbed-upload`), and the single-key hand
commands (f p i z, the arrows) are not sent: del2's commands mean other things (`zero` is its
home). Typed commands still go, and space (stop) and x (free) are safe on both.

**Views** (Tab / Shift-Tab, or F1..F6): **Main** (status bar; the servo table with every S field;
the hall, voice, display and EMG panels; messages; the command line), **Voice** (bars of the 20
probabilities of the last run, levels, a list of detections and wake events with times), **Plot**
(the selected servo's pos, target and ref over the last 10 s / 30 s / 2 min, and its duty and
current, in braille), **Servo registers** (the R lines decoded, one column per servo), **Display**
(the last frame, rendered as seen, in braille; requested with `frame` when the view opens and after
each new frame shown), **Settings** (the P lines; edit with `set`).

**Keys (normal mode):** ←/→ or 1/2/3/a select the servo (or all); ↑/↓ target ± step; PgUp/PgDn ±
10 steps; `s` cycles the step (0.5, 1, 5, 10, 45, 90°); `g` or Enter opens the command line with
`go <sel> `; `:` opens it empty; `f` free, `p` pos, `i` imp (the selected servo); `d` opens
`duty <sel> `; `w` opens `wave <sel> sine 30 2`; `z` zero; **space stops everything** (`stop`);
`x` frees everything (`free`); `r` toggles recording; `c` clears the messages; `h` or `?` help; `q`
quits (asks). **Command mode:** line editing, ↑/↓ history, Enter sends, Esc cancels; local
commands start with `:` (`:q`, `:rec`). Nudging the target uses the last target it set if that
was under 0.5 s ago (S lines lag), else the S line's.

**Recording** (`r`, `--record`): every line received, prefixed with the host time (s, 3 decimals),
and every line sent prefixed `>`, to `../data/testbed/<YYYY-mm-dd_HHMMSS>.log`.

## The simulator (`sim.py`)

`python3 testbed/sim.py` opens a pseudo-terminal, prints its path and speaks this protocol on it:
three simulated servos (first-order dynamics: duty → speed; pos mode slews to the goal at `speed`
with `accel`; imp a ramp plus a spring-damper; voltage ~8.2 V, temperature drifting, current from
the duty), a hall field that changes slowly, mic levels with noise, a V line every 160 ms with
plausible probabilities and now and then a wake word and a command, display link statistics and
a frame (F lines) with something drawn, R and P lines, every command with its OK / ERR. For
developing and showing the TUI without the hardware; `testbed.py --sim` starts it itself.

## Verified on the hardware (2026-11-11)

Servos on the LiPo (8.1-8.3 V), tendons off (pulleys free), mic, display and hall sensor
connected, no EMG.

| What | Result |
| --- | --- |
| Servos | all three online; R lines decode (firmware 3.10, model 777, max voltage 8.5 V, protection 1495 mA); 227 000 feedback reads each, 0 failed |
| Control cycle | 1.04 ms average, 1.36-1.47 ms max at 500 Hz; one overrun when commands came in a burst |
| pos | `go 1 10` from 205.5°: 10.11° (goal within one count); arrow-key nudges in the TUI followed |
| imp (del2's law) | M2 335.7° → 299.4° → 335.3° at ~60°/s (in the 1° deadband); `go 1 90`: 89.9°; a 30° sine at 2 s followed with the lag its 60°/s speed limit gives |
| duty | 20 %: ~66°/s; space (stop) → own hold, x → free |
| Hall | TMAG5273 x2 at 0x35, ~100 reads/s, 0 errors, 28-29 °C; \|B\| ~0.56 mT with no magnet near |
| Mic and voice | left −44 to −53 dBFS in the room, right silent (data on the left slot, as wired); a network run every 160 ms, 22-23 ms each, voice CPU ~39 % |
| Display | answering, 228 frames shown, 0 failed, packets ≤ 5.5 ms; the F dump decodes to the live screen and the pattern as drawn. **Whether the panel shows them the right way up is not checked** (`disp pattern`, look at the glass) |
| Chip | 35-36 °C |
| TUI | every view against the real Teensy, at 150×45 and 80×24; 2.7 % CPU |

Not tried: the hall sensor with the magnet moving, a spoken word through the air, the EMG input.
