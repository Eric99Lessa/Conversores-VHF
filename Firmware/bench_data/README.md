# Bench data (`Firmware/bench_data/`)

Shared by the bench consoles (`Firmware/web/bench.html`, started with `python3 Firmware/web/serve.py`, and
`Firmware/python/serial_telemetry.py`):

- `profiles/`: the test profiles (CSV: `t,d` | `t,d_u,d_v,d_w` | `t,IL_ref`, `#` lines as the description; rules in
  `Firmware/python/README.md`, *Profiles*). The page shows one button per file; the script lists them with `F`.
- `results/bench/`: runs on the board; `results/emulator/`: runs on the emulated bench
  (`Matlab/bench_emulator/run_bench_emulator.m`). Each run: `<name>.csv` (telemetry) and `<name>_commands.csv` (every
  command sent), `<name>` the date and time of the start (`2026-12-18_14-35-02`) unless one is given. Both consoles
  record from the connection. The page's PNGs of a run: `<name>_images/`.

Older recordings (before 2026-12-18): `Firmware/python/Tests/`.
