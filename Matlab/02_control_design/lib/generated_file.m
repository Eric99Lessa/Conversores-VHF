function file_path = generated_file(group, name)
%GENERATED_FILE Output path for a function written by matlabFunction.
%   file_path = GENERATED_FILE(group, name) returns
%   02_control_design/generated/<group>/<name>, creating the folder if needed
%   and adding it to the MATLAB path so the new function can be called
%   right away.
%
%   Example:
%       matlabFunction(expr, 'File', generated_file("IDAPBC", "IDAPBC_duty_Boost"));

    arguments
        group (1,1) string
        name  (1,1) string
    end

    control_design_dir = fileparts(fileparts(mfilename('fullpath')));
    out_dir = fullfile(control_design_dir, "generated", group);

    if ~isfolder(out_dir)
        mkdir(out_dir);
    end
    addpath(out_dir);

    file_path = fullfile(out_dir, name);
end
