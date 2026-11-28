function root = setup_paths()
%SETUP_PATHS Add the project folders to the MATLAB path.
%   root = SETUP_PATHS() adds every project folder (and its subfolders) to the
%   MATLAB path and returns the project root folder.
%
%   Run it once per MATLAB session. startup.m calls it automatically when
%   MATLAB is started in this folder.
%
%   _archive/ and external/ are intentionally NOT added, so their files can
%   never shadow the active ones. Simulink cache folders (slprj) are skipped,
%   and so is GSSAM/generated: every order there defines the same function
%   (gssam_ss) and use_gssam_order puts only one of them on the path.

    root = fileparts(mfilename('fullpath'));

    folders = ["simulink", "utils", "GSSAM", ...
               "02_control_design", "03_observers_filters", ...
               "04_simulation", "05_experiments", "06_engine_generator", "data"];

    for folder = folders
        target = fullfile(root, folder);
        if ~isfolder(target)
            continue
        end
        subfolders = strsplit(genpath(target), pathsep);
        subfolders = subfolders(~cellfun(@isempty, subfolders));
        subfolders = subfolders(~contains(subfolders, "slprj"));
        subfolders = subfolders(~contains(subfolders, fullfile("GSSAM", "generated")));
        if isempty(subfolders)
            continue
        end
        addpath(subfolders{:});
    end

    addpath(root);
end
