function link = bench_link(new)
%BENCH_LINK The emulated bench's link (BenchLink) while run_bench_emulator runs, else [].
%   link = BENCH_LINK() returns it (firmware_control_task asks once per control period); BENCH_LINK(link) sets it,
%   BENCH_LINK([]) clears it (run_bench_emulator, at its start and end).
    persistent current
    if nargin
        current = new;
    end
    link = current;
end
