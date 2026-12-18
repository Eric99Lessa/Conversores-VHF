# Emulated bench (`bench_emulator/`)

The bench without the board: the PWL plant with the firmware's controller (the MEX of `Firmware/main/control_step.c`,
`simulate_converter(..., ControllerCode="Firmware")`), driven like the board by the bench consoles.

```matlab
run_bench_emulator()                                    % Boost, DC source, resistor; 60 s of simulated time
run_bench_emulator(converter_params("Buck"), StopTime=20, Port=5556)
```

Then connect a console to `127.0.0.1:5555`:

- browser: `Firmware/web/bench.html`, **Simulation** (port 5555). `run_bench_emulator` starts the page's server (`Firmware/web/serve.py`) when it is not
  running, which opens `http://127.0.0.1:8000/bench.html` (saves in `bench_data`; `Console=false` to skip);
- script: `Firmware/python/serial_telemetry.py` with `PORT = 'socket://127.0.0.1:5555'`.

Both record each run into `Firmware/bench_data/results/emulator/` (named by the date and time of the start) and run the
profiles of `Firmware/bench_data/profiles/`.

The commands and the answers are the board's (`Firmware/main/console.c`: INFO, M, O, D, I, V, G, `?`; `B` answers
CMD_OK and changes nothing). The telemetry frames come from the firmware's own encoder (`Firmware/main/telemetry.c`
through the MEX: `fw('telem')`, `fw('encode')`), so both consoles decode, plot and record them as on the bench.

## How it differs from the board

- **Time is the simulation's**: `seq` counts control periods, `t_ctrl_s` in the CSV is simulated time. The PWL plant
  keeps up with real time here with a DC source (2026-12-18: `StepsPerPeriod=3`; 6 gives 0.67x) and runs ~20-30x slower
  with the generator or the variac (Simscape circuit); never faster (`RealTime`); `t_rel_s` is wall time.
- **Profiles run on simulated time**: the consoles send each point as `F <t> <command>`, then `F go` (`F stop` stops);
  the emulator applies each at its control period and answers `[PROFILE DONE]`. Typed commands apply at the next period.
- **Without a client the simulation waits** (its time stops) until one connects. One client at a time.
- Boots as the board: open loop, the model-free Kalman filter (`O kf`), duty 0, IL_ref 0 (the plant starts at the steady state of duty 0). The PWM mode is
  `p.converter`'s (the firmware's compile-time `PWM_MODE`); everything else is the firmware as it is flashed: the
  choices of `control_config.h`, the parameters of `calibration.h` and the gains it computes itself at each `M` command
  (`gains.c`; telemetry group 15). Change them there, not here: the next run rebuilds the MEX.
- Telemetry: `t_exec_us` is the MEX's time on this PC, `t_period_us` the nominal period, `adc_raw` 0 (no ADC model).
- Model logging: each To Workspace block keeps its last `MaxPoints` samples (memory of long runs); the consoles'
  CSV is the record.
- A rerun within ~60 s waits for the port (the last connection's TIME_WAIT).

## Files

- `run_bench_emulator.m`: the entry point (gains, the board's start, the link, the simulation).
- `BenchLink.m`: the link: `tcpserver` on localhost, raw TCP or WebSocket (the first bytes decide), the console's
  commands, profiles, frames in batches, real-time pacing. `firmware_control_task` calls `before_step` / `after_step`
  once per control period when `bench_link()` holds one.
- `bench_link.m`: the running link (a persistent), set by `run_bench_emulator`.
- `check_emulator.py`: the raw-TCP check (INFO, commands, a refused duty, closed loop, step with the PI and with the
  feedback linearization, observers switched while running, profiles, every group, CRC and seq): `python3 check_emulator.py [port] [I1 I2]` with
  `run_bench_emulator(p, StopTime=10)` running, one run per converter / source. The browser's check:
  `Firmware/web/README.md`, *Demo and checks*.
