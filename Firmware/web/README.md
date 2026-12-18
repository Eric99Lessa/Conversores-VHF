# Bench console in the browser (`bench.html`)

The bench console of `Firmware/python/serial_telemetry.py` as a web page: the same link, commands and CSV files, plus
live plots and values. Start it with

    python3 Firmware/web/serve.py

which opens `http://127.0.0.1:8000/bench.html` in the browser and gives the page `Firmware/bench_data`: profiles listed
from `profiles/`, every run saved in `results/bench/` or `results/emulator/`, nothing to pick (`serve.py`: standard
library only, reachable from this machine only, writes under `results/` only). It uses the Web Serial API: **Chrome or
Edge** (desktop); Firefox and Safari have no Web Serial (Simulation works there too through `serve.py`). No external
libraries (works offline). `run_bench_emulator` starts `serve.py` by itself when it is not running. Opened straight from
the disk (`file://`), the page moves to `serve.py` as soon as it runs (it checks every 3 s, never during a run) and
says how to start it meanwhile; only then is the folder picker (`bench_data` or `Firmware`) a last resort.

Files: `bench.html`, `bench.css`, `bench.js` (part 1: the decoder, a port of `Firmware/python/telemetry_frame.py`; part 2:
the page), `mock_serial.js` (simulated ESP32 for the demo and the self-test), `test/` (decoder test).

## Use

1. **Connect**: pick the communication ESP32's port. As the script: INFO at 921600 baud, else at 115200 then
   `B 921600`; the frame layout (groups, columns, scales) comes from the firmware's answer. The status line shows the
   port's USB ids, the baud and the `TINFO` fields. **Disconnect** sends `B 115200` (back to the boot baud, for
   `idf.py monitor`). A lost device is reconnected when it comes back.
2. **Control mode**: `M open | pi | fblin` (PI on the current, feedback linearization). The mode in the frames is shown (state word).
   **Observer**: `O none | kf | mkf` (measurements, model-free Kalman filter per signal, model-based Kalman filter); boots in `kf`.
3. **Duty**: a fraction in the `p.d0` convention (the switched IGBT: low in Boost and complementary, high in Buck), all
   phases or per phase, sent as `D <permille>` / `D u v w`. The firmware clamps to `duty_min`–`duty_max`.
4. **References**: `I <A per phase>`, `V <V>`; a raw command line for anything else (`G`, `INFO`, `?`; `B` is refused,
   the page owns the baud). Each command's `CMD_OK` / `CMD_ERR` answer shows under it.
5. **Page limits**: commands (typed or from a profile) above the duty, |IL_ref| or Vout_ref limits are refused, never
   clamped. They are a typing guard, **not a safety measure** (the firmware does not know them).
6. **Recording**: every connection is recorded from its start (Pause stops, Record resumes), into
   `Firmware/bench_data/results/bench/` (the board) or `results/emulator/` (Simulation), never downloaded. Through
   `serve.py` the rows are on disk as they are written. Opened from the disk (`file://`) instead: **Bench data folder…**
   picks `Firmware/bench_data` (no other folder is accepted; Connect and Simulation open the picker while there is
   none, and do not connect without it), the page remembers it and asks again when the browser has dropped the
   permission; the first time, Connect may need a second click to pick the port. **Name** the file, or
   leave it empty for the date and time of the start (`2026-12-18_14-35-02.csv`). A lost link ends the file; the
   reconnection starts a new one. Record / Pause as R / P in the script: `<name>.csv` with the script's exact columns (`t_rel_s, sample, t_ctrl_s, mask`, the derived
   flags, every column of every group, empty when a group was not sent) and `<name>_commands.csv` (every command sent
   since the page was opened, on the same `t_rel_s` clock). A later Record appends to the same file; a file with another
   header gets `_2`, `_3`... The rows are written to the folder while recording, but the browser makes the file
   complete only at **Pause** (or Disconnect) when written to a picked folder: pause before closing the tab (the page
   warns).
7. **Profile**: one button per CSV in `Firmware/bench_data/profiles/` (the script's profiles too; ↻ reads the folder
   again). A click shows its preview, its `#` lines as the description, and refuses it (red) when it breaks a rule. As
   `F` in the script: `t,d` | `t,d_u,d_v,d_w` | `t,IL_ref`, points ≥ 5 ms apart, the page limits. **Run** starts recording and sends each point at its time (timer in a Web Worker, so
   a background tab keeps the timing); **Stop** ends it. Set the mode first for an `IL_ref` profile.
8. **Telemetry groups**: one box per `TGROUP` (the always-sent ones locked), **Send G** sends the mask; the frame size
   and the most frames per second the baud carries are shown (below the control rate, frames are dropped and show as
   gaps). Bold: the groups in the frames now.
9. **Plots**: three panels by default (phase currents and `IL_ref`, bus voltages, the switched IGBT's duties), **Signals**
   picks any column, **+ Panel** adds one; window 50 ms–60 s or
   **From start** (the whole run since its recording started, the last 300 s at most), Pause freezes the plotted data (panels and
   signals can still be changed; the recording goes on), hover reads the
   values, **PNG** saves the window in view into the run's own folder, `<run>_images/` next to its CSV:
   `<time>_panel.png` (all the plots) and one per plot named by its signals (`<time>_z_V_LV-z_V_HV.png`, taller), with legend, axis labels and white background. Colours: MATLAB's default order, references (`IL_ref`) black.
10. **Live values** (5 Hz): every column, grey when its group is not in the frames, red when saturated (at its integer
   type's limit); flags overrun, duty clamped, saturated. Header: frames/s, gaps (samples lost), duplicates, CRC
   errors, overruns, as the script's end summary.
11. **ESP32 log**: the text lines (not the layout), show / hide, filter.

## Bluetooth

The communication ESP32 also serves the same link over Bluetooth Classic SPP (`Firmware/main/bluetooth.c`): commands
from either link, text and telemetry to both. Pair the PC with **Conversores** using the PIN `BT_PIN`
(`Firmware/main/config.h`; set your own), then **Connect** and pick it in the list (Chrome lists paired SPP devices).
On a Bluetooth port the page sends only INFO (no baud: the `B` command is UART only) and the status shows "Bluetooth".
Expect more jitter and gaps than over USB: the default frame (52 B at 1 kHz, 52 kB/s) should fit; every group (220 B)
probably not. One Bluetooth client at a time. A link that drops leaves the converter on its last command (no link-loss
stop yet, #95).

## Simulation (the emulated bench)

**Simulation** (port 5555 by default) connects to `run_bench_emulator` in MATLAB (`Matlab/bench_emulator/`): the PWL
plant with the firmware's controller, the board's commands and the firmware's frames over a WebSocket on localhost.
Needs no Web Serial (any browser through `serve.py`). Everything is as with the board, except: time is simulated (`t_ctrl_s`; the
emulator runs at real time with a DC source, slower with the generator or the variac: the header's clock shows the
simulated time, the PC's and their ratio), profiles are sent as `F <t> <command>` lines + `F go` and run on simulated
time (progress from the frames, `[PROFILE DONE]` from the emulator), no baud. When the simulation ends the page
reconnects to the next run by itself.

## Demo and checks

- In the demo and the self-test the page never uses the remembered folder (no fake runs in `results/`): the demo
  connects without it and records nothing; the self-test has a fake `bench_data` with two profiles.
- `bench.html?mock`: a simulated ESP32 (`mock_serial.js`) in place of the port, to try the page without the board. It
  answers as `console.c` / `uart_task.c` (boots at 115200, INFO with the layout of `communication.c`, B, G, M, D, I, V, CMD_OK) and
  sends 1 kHz frames from a toy plant (not the converter's model). Keep its `GROUPS` table in step with `telem_cols`.
- `bench.html?mock=bt` / `?mock=auto-bt`: the same as a Bluetooth port (any baud works, `B` refused); the self-test
  then shows `"bluetooth": true` and no `B` in `"sent"`.
- `bench.html?mock=auto`: scripted session (baud fallback, groups, commands, a refused command, the recording started
  by the connection, a panel added while the plots are paused (`paused_new_panel_pixels` > 0), recording into the fake
  folder twice, the profile buttons, a profile run, a refused profile) whose report goes into `<pre id="selftest">`:
  ```
  google-chrome --headless=new --disable-gpu --virtual-time-budget=5000 --dump-dom "file://$PWD/bench.html?mock=auto" | sed -n '/selftest/,/<\/pre>/p'
  ```
  Through `serve.py` (its file API): `python3 serve.py --port 8766 --data <scratch>/bd --no-browser` with the two
  profiles of the fake folder in `<scratch>/bd/profiles/` (`il_steps.csv`, `too_close.csv`, as in `mock_serial.js`), then
  the same command on `http://127.0.0.1:8766/bench.html?mock=auto&server`: the files land in `<scratch>/bd/results/bench/`.
  With the CPU busy (e.g. MATLAB simulating) the virtual time may never reach the budget and the command hangs: rerun
  when idle. Expect `"errors": []`, `gaps` 0, `crc_errors` 0, one header per file (`results/bench/<date_time>.csv` and
  `selftest.csv`), the `D 950.0` refused by the page limit. Longer budgets hang (5.5 s at times, 15 s always): keep 5 s.
- Decoder against `telemetry_frame.py`: `python3 test/make_vectors.py [seed]` writes `test/vectors.js` (random layout,
  frames, text, bad CRCs, unknown masks, stray magic bytes, random chunks, decoded by the Python), then
  ```
  google-chrome --headless=new --disable-gpu --dump-dom "file://$PWD/test/decoder_test.html" | grep -A3 'id="result"'
  ```
  must print `PASS` (every event, derived flag and CSV number format equal; `fmtG` = Python's `.6g`, round-half-even).
  After changing either decoder, run both.
- Against the emulator: `test/sim_test.html` drives the page in an iframe (connect, open loop, refused duty, closed
  loop, a profile on simulated time). Serve this folder (`python3 -m http.server 8765 --bind 127.0.0.1`), open
  `http://127.0.0.1:8765/test/sim_test.html?port=5555`, then start `run_bench_emulator(StopTime=4)` in MATLAB; the JSON
  report appears in the page (headless: it also requests `/sim_test_result?<report>`, in the server's log). Expect
  `"errors": []`, the status *Connected to the simulation*, IL1 near 8 A in `closed`, `Profile done` and gaps 0.

## Not yet

- No stop / PWM-disable command: the firmware has none (task_plan.md, safety item).
- Not run on the board yet (findings.md *Untested changes*).
