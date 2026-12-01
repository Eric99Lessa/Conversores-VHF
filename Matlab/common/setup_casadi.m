function casadi_dir = setup_casadi(casadi_dir)
%SETUP_CASADI Put CasADi (https://web.casadi.org/get/) on the MATLAB path, without a
%   hard-coded path in the scripts. CasADi is not in the repository (it is ~260 MB and
%   platform specific: each machine installs the build for its OS and MATLAB).
%
%   SETUP_CASADI() looks, in this order, for:
%     1. CasADi already on the path (e.g. added in startup.m or Set Path);
%     2. the folder saved on this machine, getpref("Conversores", "casadi_path");
%     3. the environment variable CASADI_PATH;
%     4. a folder casadi-* (with +casadi inside) in ~/Documents, ~ or ~/MATLAB
%        (the newest by name).
%   The folder found is saved with setpref, so the next session finds it at step 2.
%   SETUP_CASADI(folder) uses and saves that folder (e.g. on a new machine).
%   Returns the folder used ("" if CasADi was already on the path).

    if nargin > 0
        add_folder(casadi_dir);
        return
    end
    if exist("casadi.SX", "class") == 8
        casadi_dir = "";
        return
    end
    candidates = strings(0, 1);
    if ispref("Conversores", "casadi_path")
        candidates(end+1) = string(getpref("Conversores", "casadi_path"));
    end
    if ~isempty(getenv("CASADI_PATH"))
        candidates(end+1) = string(getenv("CASADI_PATH"));
    end
    home = string(char(java.lang.System.getProperty("user.home")));
    for base = fullfile(home, ["Documents", "", "MATLAB"])
        d = dir(fullfile(base, "casadi-*"));
        d = d([d.isdir]);
        names = sort(string({d.name}), "descend");
        candidates = [candidates; fullfile(base, names(:))]; %#ok<AGROW>
    end
    for c = candidates.'
        if isfolder(fullfile(c, "+casadi"))
            add_folder(c);
            casadi_dir = c;
            return
        end
    end
    error("setup_casadi:notFound", ...
        "CasADi not found. Download the MATLAB build for this machine from " + ...
        "https://web.casadi.org/get/, extract it and run setup_casadi(""<folder>"") once " + ...
        "(or set CASADI_PATH, or put it in ~/Documents/casadi-*).");
end

function add_folder(casadi_dir)
    casadi_dir = string(casadi_dir);
    if ~isfolder(fullfile(casadi_dir, "+casadi"))
        error("setup_casadi:invalid", "%s is not a CasADi folder (no +casadi inside).", casadi_dir);
    end
    addpath(casadi_dir);
    setpref("Conversores", "casadi_path", char(casadi_dir));
end
