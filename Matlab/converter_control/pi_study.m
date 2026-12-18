%% PI study: the PI current control and its variations
% current_control_test with its "PI" run list: same sources, operating point, gains, metrics and figures (settings there):
% the PI with burst (firmware) and with DMA sampling, and the DMA with the
% algebraic estimator (y = a + b*t on each block) instead of the model Kalman filter. Its gains (crossover, phase) have their own sweep: pi_design_sweep.m.
% Other observers: observers in current_control_test. To add a variation: its run in the "PI" list there.
% Equations: docs/pi.html. Results: results/pi_<run names>_<stamp>/ (with docs = true in current_control_test: that page's data, docs/pi_data.js).
study = "PI";
current_control_test
