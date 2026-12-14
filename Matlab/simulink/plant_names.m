function names = plant_names()
%PLANT_NAMES The plants simulate_converter runs (its Plant= option), in the order of the docs.
%   The one list: simulate_converter validates Plant= against it and plant_models/run_plant_study
%   runs every name in it, so a plant added here is studied too. The position after Simscape is the
%   plant's fixed colour in every figure (plot_signals): append new plants, do not reorder.
    names = ["Simscape", "SPS", "PWL", "Triangle", "GSSAM", "GSSAM_expint", "GSSAM_DCM", "CasADi"];
end
