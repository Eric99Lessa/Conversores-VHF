# Bench serial console (`serial_telemetry.py`)

`python3 serial_telemetry.py`: finds the communication ESP32, switches it to the telemetry baud, logs the binary
telemetry to `Firmware/bench_data/results/bench/<name>.csv` (`results/emulator/` with the emulated bench; `<name>` the
date and time of the start unless one is typed; recording from the connection, P / R pause and resume) and forwards commands (`H` lists them): `M`, `D`,
`V`, `I` as in `Firmware/main/console.c`, plus `G` (telemetry groups) and `F` (profiles).

In the browser: `Firmware/web/bench.html` (Chrome / Edge, Web Serial) does the same with live plots and values, and
writes the same CSV files (`Firmware/web/README.md`).

Over Bluetooth (`Firmware/main/bluetooth.c`): pair with *Conversores* (PIN `BT_PIN` in `Firmware/main/config.h`),
bind it (`sudo rfcomm bind 0 <address>`) and set `PORT = '/dev/rfcomm0'`. The baud does not matter there; the firmware
answers the script's `B` with `CMD_ERR` (UART only), which is harmless.

The emulated bench (`Matlab/bench_emulator/run_bench_emulator.m`: PWL plant, firmware controller): set
`PORT = 'socket://127.0.0.1:5555'`. No baud there; `F <file.csv>` sends the profile as `F <t> <command>` lines + `F go`,
and the emulator runs it on simulated time (`[PROFILE DONE]` when finished).

Files: `serial_telemetry.py` (console, connection, CSV, profiles), `telemetry_frame.py` (frame layout, decoder, CRC,
derived flags).

## Telemetry

One binary frame per control period (1 kHz), forwarded unchanged by the communication ESP32 (task_plan_completed.md Phase 13):

`magic 0xCAFE | seq | mask | groups of the mask | CRC16`, every value an integer times a scale (`int16` mostly).

The layout (groups, column names, types, scales, `period_ticks`, `DUTY_MIN/MAX`) is not hard-coded in Python: the
script sends `INFO` on connecting and the firmware answers with `TINFO` / `TGROUP` lines (`telem_print_info`,
`Firmware/main/communication.c`, the single definition). Groups:

| id | group | values | sent |
|---|---|---|---|
| 0 | state word (PWM mode bits 0-1, control mode bits 2-5, observer bits 6-9), execution time, period [us] | 3 | always |
| 1 | `z`: measurements (`z_I_HV` is the pseudo-measurement without its sensor) | 6 | always |
| 2 | `x`: the observer's estimates (`O none\|kf\|mkf`) | 6 | always |
| 3 | `IL_ref` used: the `I` command, or the voltage loop's output with `VOLTAGE_CTRL` on (`vctrl` in `TINFO`); no meaning in open loop | 1 | always |
| 4 | applied duty, read back from the MCPWM (sent as ticks, CSV as fraction): `d_bot_*`, `d_top_*` | 6 | always |
| 5 | controller duty before quantization `d_*_ctrl_*` | 6 | `G` |
| 6 | open-loop command `d_cmd_*` | 3 | `G` |
| 7-9 | `x_pred`, `x_dot`, `x_dot_model` | 6, 6, 4 | `G` |
| 10, 11 | `theta_sys` (RL, VD per phase), `theta_load` (G, IDC) | 6, 2 | `G` |
| 12 | `err_I`, `int_err_I` | 6 | `G` |
| 13 | ADC counts | 5 | `G` |
| 14 | KF covariances p11, p12, p22 (float32; `mkf`: p11 its diagonal, the rest 0; `none`: 0) | 18 | `G` |
| 15 | `Kp_i`, `Ki_i`: gains of the current law, computed by the firmware at each `M` (`gains.c`; float32; 0 in open loop or while the source is off) | 2 | `G` |

- `G` lists the groups (`*` = in the frames now); `G 5 10` sends groups 5 and 10 besides the always-sent ones; `G -`
  only the always-sent ones.
- Rate: default frame 52 B, 1 kHz at 921600 baud. Every group: 220 B, ~440 frames/s. When a frame does not fit the
  UART the ESP32 drops it; the PC sees it as a gap in `seq`.
- Baud: the ESP32 boots at 115200; the script sends `B 921600` (`BAUD_FAST`) and follows, and sends `B 115200` on `Q`.
  921600 works with every USB-serial bridge of the ESP32-WROOM boards; raise `BAUD_FAST` once the chip is known.
- CSV columns: `t_rel_s` (PC clock), `sample` (control periods, from `seq` unwrapped), `t_ctrl_s` (= sample / 1 kHz,
  the time base to use), `mask`, derived flags `pwm_mode`, `ctrl_mode`, `observer`, `overrun` (period > 1.1 control periods or
  execution time > 1 period), `duty_clamped` (switched IGBT's applied duty at `DUTY_MIN` / `DUTY_MAX`), then every
  column of every group (empty when the group was not sent). A file that exists with another header gets `_2`, `_3`...
- Values at the limits of their integer type are saturated (shown on `Show`); the scales are in
  `communication.c` (`TS_*`).
- At the end: frames, gaps (samples lost), duplicates, overruns, CRC errors.

## Profiles (`F`, `F <name>`, `F stop`)

A test profile sends one command per point at its time, like `p.duty_profile` / `ctrl.IL_ref_profile` in the
simulation: open-loop duty (`D`) or closed-loop current reference (`I`; set the mode with `M` first). `F` also starts
recording. Files are CSV (`#` lines are comments) in `Firmware/bench_data/profiles/` (shared with the browser console;
`F` lists them, `F <name>` with or without `.csv`, or a path):

| header | command sent |
|---|---|
| `t,d` | `D <permille>`, all phases |
| `t,d_u,d_v,d_w` | `D <u> <v> <w>`, per phase |
| `t,IL_ref` | `I <A>` (per phase) |

- `t` [s] from the start of the profile; each value is held until the next point.
- Points must be at least 5 ms apart: the communication ESP32 forwards one command per SPI exchange, one exchange per
  control period (1 ms); `D <u> <v> <w>` takes three exchanges (the phases change 1 ms apart).
- `d` is a fraction in the convention of the firmware's `D` command: the low IGBT (`d_bot`) in Boost and
  complementary mode, the high IGBT in Buck, as the simulation's `p.d0`. Until 2026-12-16 it was `d_top` in complementary
  mode: `d_cmd_*` of older complementary recordings, and profiles written for them, are `1 - d`.
- Every command sent (typed or from a profile) goes to `results/<bench|emulator>/<name>_commands.csv` on the PC clock (`t_rel_s`), to
  align the profile with the data.

Examples: `duty_step.csv` (0.383 -> 0.617 at 1 s), `il_ref_steps.csv` (10 / 14 / 16 A). Older recordings (before
2026-12-18) are in `Firmware/python/Tests/`.
