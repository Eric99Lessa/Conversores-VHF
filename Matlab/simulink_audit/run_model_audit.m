function findings = run_model_audit(options)
%RUN_MODEL_AUDIT Audit every Simulink model of the project and write the audit report.
%   findings = RUN_MODEL_AUDIT() runs audit_simulink_model (skill simulink-diagram-design,
%   .claude/skills/simulink-diagram-design/scripts) on every .slx under Matlab/ (except work/
%   and external/), runs the algebraic-loop check of interleaved_3ph_converter in each of its run
%   configurations (plants and modes), and writes, next to this file:
%     report.md     one section per model: verdict, open findings, accepted ones, notes
%     findings.csv  one row per finding: model, file, rule, status, path, detail, reason
%   Each finding gets a status:
%     open       something wrong: fix it, or accept it (accepted_findings.csv, with a reason)
%     accepted   reviewed and accepted (matches a row of accepted_findings.csv)
%     legacy     the model is in simulink/legacy/ (not maintained)
%     unchecked  the algebraic-loop check could not run (subsystem file, or no run variables)
%     info       information only (top model without a data dictionary)
%   findings is the table written to findings.csv.
%
%   RUN_MODEL_AUDIT(Models=["half_bridge_3ph", "PWM_Shifter"]) audits only those models and
%   writes report_partial.md / findings_partial.csv instead (the full report is kept).
%   RUN_MODEL_AUDIT(LoopConfigs=false) skips the per-configuration loop check (8 compiles).
%
%   See README.md in this folder.

arguments
    options.Models (1,:) string = string.empty
    options.LoopConfigs (1,1) logical = true
end

proj = currentProject();
root = proj.RootFolder;
here = fileparts(mfilename('fullpath'));
addpath(fullfile(root, "..", ".claude", "skills", "simulink-diagram-design", "scripts"));
warnState = warning('off', 'all');
cleanup = onCleanup(@() warning(warnState)); %#ok<NASGU>

files = dir(fullfile(root, "**", "*.slx"));
files = files(~contains(string({files.folder}), filesep + ["work", "external", "slprj"]));
[~, names] = fileparts(string({files.name}));
if ~isempty(options.Models)
    keep = ismember(names, options.Models);
    files = files(keep); names = names(keep);
end
[names, order] = sort(names); files = files(order);

accepted = readAccepted(fullfile(here, "accepted_findings.csv"));
notes = readtable(fullfile(here, "model_notes.csv"), 'TextType', 'string', 'Delimiter', ',');

rows = table();
info = table();
for k = 1:numel(files)
    m = names(k);
    file = string(erase(fullfile(files(k).folder, files(k).name), root + filesep));
    wasLoaded = bdIsLoaded(m);
    load_system(fullfile(files(k).folder, files(k).name));
    isLegacy = contains(file, "legacy");
    doLoops = m ~= "interleaved_3ph_converter" && ~isLegacy;
    evalc('t = audit_simulink_model(m, AlgebraicLoops=doLoops);');
    if m == "interleaved_3ph_converter" && options.LoopConfigs
        t = [t; switchingLoopRows()]; %#ok<AGROW>
    end
    t.Path = erase(strrep(t.Path, newline, " "), m + "/");
    t.Model = repmat(m, height(t), 1);
    t.File = repmat(file, height(t), 1);
    [t.Status, t.Reason] = classify(t, isLegacy, accepted);
    rows = [rows; t(:, ["Model", "File", "Rule", "Status", "Path", "Detail", "Reason"])]; %#ok<AGROW>
    info = [info; table(m, file, string(get_param(m, 'BlockDiagramType')), isLegacy, ...
        numel(find_system(m, 'MatchFilter', @Simulink.match.allVariants, 'Type', 'Block')), ...
        'VariableNames', ["Model", "File", "Kind", "Legacy", "Blocks"])]; %#ok<AGROW>
    if ~wasLoaded
        close_system(m, 0);
    end
end
findings = rows;

suffix = "";
if ~isempty(options.Models), suffix = "_partial"; end
writetable(findings, fullfile(here, "findings" + suffix + ".csv"));
writeReport(fullfile(here, "report" + suffix + ".md"), findings, info, notes, options);
nOpen = sum(findings.Status == "open");
fprintf("Model audit: %d models, %d open findings. Report: %s\n", numel(names), nOpen, ...
    fullfile(here, "report" + suffix + ".md"));
end

function t = switchingLoopRows()
% Algebraic-loop check of interleaved_3ph_converter in each run configuration.
cfg = {};
p = converter_params("Boost");
cfg(end+1, :) = {"Boost, open loop", simulate_converter(p, Plant="Simscape", SimulationInputOnly=true)};
cfg(end+1, :) = {"Boost, PI + observer", simulate_converter(p, Plant="Simscape", SimulationInputOnly=true, ...
    Controller=controller_settings(p, Mode="PI", Kp_i=0.01, Ki_i=10, IL_ref=5, Observer=true))};
cfg(end+1, :) = {"Boost, feedback linearization", simulate_converter(p, Plant="Simscape", SimulationInputOnly=true, ...
    Controller=controller_settings(p, Mode="FeedbackLinearization", IL_ref=5))};
p = converter_params("Buck");
cfg(end+1, :) = {"Buck, open loop", simulate_converter(p, Plant="Simscape", SimulationInputOnly=true)};
p = converter_params("Bidirectional", LV="Resistor", HV="DC");
cfg(end+1, :) = {"Bidirectional (source HV), open loop", simulate_converter(p, Plant="Simscape", SimulationInputOnly=true)};
cfg(end+1, :) = {"SPS, Bidirectional (source HV), open loop", simulate_converter(p, Plant="SPS", SimulationInputOnly=true)};
p = converter_params("Bidirectional");
cfg(end+1, :) = {"Bidirectional (source LV), open loop", simulate_converter(p, Plant="Simscape", SimulationInputOnly=true)};
cfg(end+1, :) = {"Bidirectional (source LV), feedback linearization", simulate_converter(p, Plant="Simscape", SimulationInputOnly=true, ...
    Controller=controller_settings(p, Mode="FeedbackLinearization", IL_ref=5))};
cfg(end+1, :) = {"SPS, Bidirectional (source LV), open loop", simulate_converter(p, Plant="SPS", SimulationInputOnly=true)};
cfg(end+1, :) = {"GSSAM_expint, Bidirectional (source LV), open loop", simulate_converter(p, Plant="GSSAM_expint", SimulationInputOnly=true)};
p = converter_params("Boost");
cfg(end+1, :) = {"GSSAM (ode45), Boost, PI", simulate_converter(p, Plant="GSSAM", SimulationInputOnly=true, ...
    Controller=controller_settings(p, Mode="PI", Kp_i=0.01, Ki_i=10, IL_ref=5))};
p = converter_params("Bidirectional", LV="Resistor", HV="DC");
cfg(end+1, :) = {"GSSAM_expint, Bidirectional (source HV), open loop", simulate_converter(p, Plant="GSSAM_expint", SimulationInputOnly=true)};
p = converter_params("Boost");
cfg(end+1, :) = {"GSSAM_expint, Boost, PI", simulate_converter(p, Plant="GSSAM_expint", SimulationInputOnly=true, ...
    Controller=controller_settings(p, Mode="PI", Kp_i=0.01, Ki_i=10, IL_ref=5))};
cfg(end+1, :) = {"PWL, Boost, PI", simulate_converter(p, Plant="PWL", SimulationInputOnly=true, ...
    Controller=controller_settings(p, Mode="PI", Kp_i=0.01, Ki_i=10, IL_ref=5))};
cfg(end+1, :) = {"GSSAM_DCM, Boost, PI", simulate_converter(p, Plant="GSSAM_DCM", SimulationInputOnly=true, ...
    Controller=controller_settings(p, Mode="PI", Kp_i=0.01, Ki_i=10, IL_ref=5))};
cfg(end+1, :) = {"Triangle, Boost, PI", simulate_converter(p, Plant="Triangle", SimulationInputOnly=true, ...
    Controller=controller_settings(p, Mode="PI", Kp_i=0.01, Ki_i=10, IL_ref=5))};
p = converter_params("Bidirectional", LV="Resistor", HV="DC");
cfg(end+1, :) = {"PWL, Bidirectional (source HV), open loop", simulate_converter(p, Plant="PWL", SimulationInputOnly=true)};
cfg(end+1, :) = {"GSSAM_DCM, Bidirectional (source HV), open loop", simulate_converter(p, Plant="GSSAM_DCM", SimulationInputOnly=true)};
cfg(end+1, :) = {"Triangle, Bidirectional (source HV), open loop", simulate_converter(p, Plant="Triangle", SimulationInputOnly=true)};
p = converter_params("Boost", LV="Generator", HV="Resistor");
cfg(end+1, :) = {"PWL, Boost, generator (LV), open loop", simulate_converter(p, Plant="PWL", SimulationInputOnly=true)};
cfg(end+1, :) = {"GSSAM_DCM, Boost, generator (LV), open loop", simulate_converter(p, Plant="GSSAM_DCM", SimulationInputOnly=true)};
cfg(end+1, :) = {"Triangle, Boost, generator (LV), open loop", simulate_converter(p, Plant="Triangle", SimulationInputOnly=true)};
p = converter_params("Boost", LV="DC", HV="ZIP");
cfg(end+1, :) = {"PWL, Boost, ZIP load (HV), open loop", simulate_converter(p, Plant="PWL", SimulationInputOnly=true)};
cfg(end+1, :) = {"Triangle, Boost, ZIP load (HV), open loop", simulate_converter(p, Plant="Triangle", SimulationInputOnly=true)};
t = table(string.empty(0, 1), string.empty(0, 1), string.empty(0, 1), 'VariableNames', ["Rule", "Path", "Detail"]);
for i = 1:size(cfg, 1)
    evalc('r = audit_simulink_model("interleaved_3ph_converter", SimulationInput=cfg{i, 2});');
    r = r(r.Rule == "loops", :);
    if height(r) == 0
        t = [t; table("loops-ok", cfg{i, 1}, "no algebraic loop", 'VariableNames', t.Properties.VariableNames)]; %#ok<AGROW>
    else
        t = [t; table("loops", cfg{i, 1}, r.Detail(1), 'VariableNames', t.Properties.VariableNames)]; %#ok<AGROW>
    end
end
end

function a = readAccepted(file)
a = readtable(file, 'TextType', 'string', 'Delimiter', ',', 'CommentStyle', '#');
end

function [status, reason] = classify(t, isLegacy, accepted)
n = height(t);
status = repmat("open", n, 1);
reason = repmat("", n, 1);
for i = 1:n
    if t.Rule(i) == "loops-ok"
        status(i) = "info";
    elseif t.Rule(i) == "dictionary"
        status(i) = "info";
    elseif t.Rule(i) == "loops" && startsWith(t.Detail(i), "not checked")
        status(i) = "unchecked";
    end
    for j = 1:height(accepted)
        if matches(t.Model(i), glob(accepted.model(j))) && matches(t.Rule(i), glob(accepted.rule(j))) ...
                && matches(t.Path(i), glob(accepted.path(j)))
            status(i) = "accepted";
            reason(i) = accepted.reason(j);
            break
        end
    end
    if isLegacy && status(i) == "open"
        status(i) = "legacy";
        reason(i) = "model in simulink/legacy (not maintained)";
    end
end
end

function p = glob(s)
% '*' wildcard pattern for matches().
parts = split(s, "*");
p = parts(1);
for k = 2:numel(parts)
    p = p + wildcardPattern + parts(k);
end
end

function writeReport(file, f, info, notes, options)
fid = fopen(file, 'w');
c = onCleanup(@() fclose(fid));
w = @(varargin) fprintf(fid, varargin{:});
w("# Simulink model audit\n\n");
w("Generated by `run_model_audit.m` on %s (MATLAB %s). Do not edit by hand: rerun it.\n", ...
    string(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')), version('-release'));
if ~isempty(options.Models)
    w("\nPartial run: %s.\n", strjoin(options.Models, ", "));
end
w("\nStatus: **open** = something wrong (fix, or accept in `accepted_findings.csv` with a reason); ");
w("**accepted** = reviewed; **legacy** = `simulink/legacy/`, not maintained; ");
w("**unchecked** = algebraic-loop check could not run; **info** = information.\n\n");

w("## Summary\n\n| Model | File | Kind | Blocks | Verdict | Open | Accepted | Legacy | Unchecked |\n");
w("|---|---|---|--:|---|--:|--:|--:|--:|\n");
for i = 1:height(info)
    g = f(f.Model == info.Model(i), :);
    w("| [`%s`](#%s) | `%s` | %s | %d | %s | %d | %d | %d | %d |\n", info.Model(i), lower(info.Model(i)), ...
        info.File(i), info.Kind(i), info.Blocks(i), verdict(info(i, :), g), sum(g.Status == "open"), ...
        sum(g.Status == "accepted"), sum(g.Status == "legacy"), sum(g.Status == "unchecked"));
end

for i = 1:height(info)
    m = info.Model(i);
    g = f(f.Model == m, :);
    w("\n## %s\n\n`%s` · %s · %d blocks · **%s**\n\n", m, info.File(i), info.Kind(i), info.Blocks(i), verdict(info(i, :), g));
    nr = notes(notes.model == m, :);
    if height(nr)
        w("%s\n\n", nr.context(1));
        if strlength(nr.recommendation(1)), w("Recommended: %s\n\n", nr.recommendation(1)); end
    end
    section(w, "Open findings", g(g.Status == "open", :), false);
    loopsOk = g(g.Rule == "loops-ok", :);
    if height(loopsOk)
        w("Algebraic loops, by configuration: none in %s.\n\n", strjoin(loopsOk.Path, "; "));
    end
    section(w, "Not checked", g(g.Status == "unchecked", :), false);
    section(w, "Accepted", g(g.Status == "accepted", :), true);
    lg = g(g.Status == "legacy", :);
    if height(lg)
        r = groupcounts(lg, "Rule");
        w("Legacy findings (not maintained): %s.\n\n", strjoin(r.Rule + " " + r.GroupCount, ", "));
    end
    infoRows = g(g.Status == "info" & g.Rule ~= "loops-ok", :);
    for j = 1:height(infoRows), w("Info: %s.\n\n", infoRows.Detail(j)); end
end
end

function section(w, title, g, withReason)
if height(g) == 0, return, end
w("### %s (%d)\n\n", title, height(g));
if withReason
    w("| Rule | Where | Detail | Reason |\n|---|---|---|---|\n");
    for j = 1:height(g), w("| %s | `%s` | %s | %s |\n", g.Rule(j), g.Path(j), esc(g.Detail(j)), esc(g.Reason(j))); end
else
    w("| Rule | Where | Detail |\n|---|---|---|\n");
    for j = 1:height(g), w("| %s | `%s` | %s |\n", g.Rule(j), g.Path(j), esc(g.Detail(j))); end
end
w("\n");
end

function s = esc(s)
s = replace(s, ["|", newline], ["\|", " "]);
end

function v = verdict(info, g)
if info.Legacy
    v = "Legacy";
elseif any(g.Status == "open")
    v = "Has open findings";
else
    v = "Clean";
end
end
