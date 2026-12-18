%% Model-free study: the model-free current control and its variations (simulation only, not in the firmware)
% current_control_test with its "ModelFree" run list: same sources, operating point, gains, metrics and figures
% (settings there), DMA sampling only. Each law with and without the reference prefilter:
%   MF, F constant   F of IL_dot = F + alpha*u = the mean slope of the last DMA block
%   MF, F linear     F = a + b*t over the block, predicted to the middle of the next hold (runs away with the variac, #81)
%   MF discrete      F constant, and the load-side voltage's change until the next hold (its slope and the new duty, L and C)
%   FL, FL discrete  references: the same two inversions with the model instead of the estimate of F
% To add a variation: an option in controller/controller_settings.m, its law in controller/control_task.m, its run in
% current_control_test (the "ModelFree" list). Equations: docs/model_free.html. Results: results/modelfree_<run names>_<stamp>/
% (with docs = true in current_control_test: that page's data, docs/model_free_data.js).
study = "ModelFree";
current_control_test
