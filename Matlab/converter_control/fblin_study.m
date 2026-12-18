%% Feedback linearization study: the law and its variations
% current_control_test with its "FL" run list: same sources, operating point, gains, metrics and figures (settings there).
% Each with burst (firmware) and DMA sampling, with and without the reference prefilter, and the DMA
% with the algebraic estimator (y = a + b*t on each block) instead of the model Kalman filter:
%   FL               the model inverted at the sample (the firmware's law, which has no prefilter)
%   FL discrete      the model inverted over the 1 ms hold (simulation only)
% Other observers: observers in current_control_test. To add a variation: its run in the "FL" list there.
% Equations: docs/fblin.html. Results: results/fl_<run names>_<stamp>/ (with docs = true in current_control_test: that page's data, docs/fblin_data.js).
study = "FL";
current_control_test
