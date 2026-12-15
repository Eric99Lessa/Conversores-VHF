function issues = audit_simulink_model(model, options)
%AUDIT_SIMULINK_MODEL Check a Simulink model against the project's diagram conventions.
%   issues = audit_simulink_model(model) loads MODEL (name or .slx path), checks the
%   mechanical rules of the simulink-diagram-design skill and prints one line per finding.
%   ISSUES is a table (Rule, Path, Detail). Contents of referenced subsystems
%   (Subsystem Reference blocks) are skipped: audit those files on their own.
%
%   Rules checked:
%     default-name   a shown block name that is the library default (Constant1, Gain, Subsystem2);
%                    a single Ground / Solver Configuration / Clock is allowed
%     no-label       signal without a name entering a Bus Creator / Mux or leaving a
%                    Bus Selector / Demux (bus element names come from signal names); lines
%                    from a From or into a Goto are exempt (the icon shows the tag)
%     literal        numeric literal (other than 0, +-1, 2) in a block parameter that differs
%                    from the library default: the value should come from p or a dictionary
%     overlap        two blocks whose rectangles overlap
%     crossing       two different lines (signal or physical) that cross, or run on top of
%                    each other, in the same diagram; branches of one line, and physical lines
%                    sharing a port (one electrical node), don't count
%     diagonal       a line (signal or physical) with a segment neither horizontal nor
%                    vertical (more than 1 px off): route it with right angles
%     unconnected    Simulink input or output port with no line
%     description    model (or top-level subsystem) without a Description
%     dictionary     top model not linked to a data dictionary (info; subsystem files take
%                    their data from the parent)
%     loops          algebraic loops: the model is compiled and initialized (a zero-length
%                    simulation) with the algebraic-loop diagnostics set to error. Pass the
%                    run's variables with SimulationInput=simIn (the project's run function
%                    should be able to return it without simulating); without it the model is
%                    compiled from the base workspace / its data dictionary.
%                    Subsystem files can't be compiled alone: check them through their parent.
%
%   issues = audit_simulink_model(model, SimulationInput=simIn, AlgebraicLoops=false)
%   skips the loop check (it costs one compile).
%
%   Example:
%     audit_simulink_model("my_model")
%     audit_simulink_model("my_model", SimulationInput=simIn)

arguments
    model (1,1) string
    options.SimulationInput = []
    options.AlgebraicLoops (1,1) logical = true
end

[~, model] = fileparts(model);
load_system(model);
rows = cell(0, 3);

blocks = find_system(model, 'MatchFilter', @Simulink.match.allVariants, ...
    'LookUnderMasks', 'none', 'FollowLinks', 'off', 'Type', 'Block');
blocks = blocks(~cellfun(@(b) insideReference(b, model), blocks));

defaultNames = ["Subsystem", "Constant", "Gain", "Sum", "Add", "Subtract", "Product", ...
    "Divide", "Scope", "Terminator", "Bus Creator", "Bus Selector", "Mux", "Demux", ...
    "Solver Configuration", "Zero-Order Hold", "Unit Delay", "Saturation", "Switch", ...
    "Integrator", "Transfer Fcn", "MATLAB Function", "Data Type Conversion", ...
    "Connection Label", "Electrical Reference", "Gate Driver", "Ground", "From", "Goto", ...
    "In", "Out", "In1", "Out1", "Inport", "Outport", "Memory", "Relational Operator", ...
    "Logical Operator", "Abs", "Sign", "Math Function", "Rate Transition", ...
    "To Workspace", "Clock", "Display", "Selector", "Merge", "Variant Subsystem"];
selfExplanatory = ["Ground", "Electrical Reference", "Solver Configuration", "Clock", ...
    "Terminator", "Scope"];
skipParams = "^(Port|Ports|Inputs|Outputs|NumInputPorts|Priority|Tag|SampleTime|" + ...
    "PortDimensions|Dimensions|ZeroCross|Elements|IconShape|ListOfSigns|Operator|Multiplication|" + ...
    "OutputSignals|InputSignals|BusSelectionMode|Position|Orientation|\w*[Ss]eed|\w*_?[Oo]ption|\w*UpperLimit|Iterations|MaxIter\w*)$";

for k = 1:numel(blocks)
    b = blocks{k};
    name = string(get_param(b, 'Name'));
    btype = string(get_param(b, 'BlockType'));

    % default-name: only for names shown on the diagram
    if strcmp(get_param(b, 'ShowName'), 'on')
        base = strtrim(regexprep(name, '\d+$', ''));
        ref = string(get_param(b, 'ReferenceBlock'));
        refName = "";
        if ref ~= ""
            refName = regexprep(extractAfter(ref, find(char(ref) == '/', 1, 'last')), '\d+$', '');
        end
        singleton = base == name && any(name == selfExplanatory);
        if ~singleton && (any(base == defaultNames) || base == btype || (refName ~= "" && base == refName))
            rows(end+1, :) = {"default-name", b, "name it by what it does, or hide the name"}; %#ok<AGROW>
        end
    end

    % literal: numeric constants in dialog parameters (masked blocks: their mask parameters)
    isSolver = contains(get_param(b, 'ReferenceBlock'), 'Solver Configuration');
    isPlainSubsystem = btype == "SubSystem" && strcmp(get_param(b, 'Mask'), 'off');
    if ~isSolver && btype ~= "Clock" && ~isPlainSubsystem
        params = get_param(b, 'DialogParameters');
        if isstruct(params)
            for f = string(fieldnames(params))'
                if ~isempty(regexp(f, skipParams, 'once')), continue, end
                try
                    v = get_param(b, f);
                catch
                    continue
                end
                if ~(ischar(v) || isstring(v)), continue, end
                v = strtrim(string(v));
                num = str2double(v);
                if ~isnan(num) && ~any(num == [0 1 -1 2]) ...
                        && ~isempty(regexp(v, '^[-+]?[\d.]+(e[-+]?\d+)?$', 'once')) ...
                        && ~equalsLibraryDefault(b, f, v)
                    rows(end+1, :) = {"literal", b, f + " = " + v}; %#ok<AGROW>
                end
            end
        end
    end

    % unconnected Simulink ports (physical ports are left to model_check); choices of a
    % Variant Subsystem and their ports are connected implicitly
    if inVariantSubsystem(b), continue, end
    ph = get_param(b, 'PortHandles');
    for i = 1:numel(ph.Inport)
        if get_param(ph.Inport(i), 'Line') == -1
            rows(end+1, :) = {"unconnected", b, "input " + i}; %#ok<AGROW>
        end
    end
    for i = 1:numel(ph.Outport)
        if get_param(ph.Outport(i), 'Line') == -1
            rows(end+1, :) = {"unconnected", b, "output " + i}; %#ok<AGROW>
        end
    end
end

% no-label: Simulink lines (not physical connections) at interface blocks
lines = find_system(model, 'MatchFilter', @Simulink.match.allVariants, ...
    'LookUnderMasks', 'none', 'FollowLinks', 'off', 'FindAll', 'on', 'Type', 'line');
srcTypes = ["BusSelector", "Demux"];
dstTypes = ["BusCreator", "Mux"];
for L = lines'
    src = get_param(L, 'SrcPortHandle');
    if src == -1 || ~strcmp(get_param(src, 'PortType'), 'outport'), continue, end
    if ~isempty(get_param(L, 'Name')) || get_param(L, 'LineParent') ~= -1
        continue % named, or a branch segment (the trunk carries the label)
    end
    parent = string(get_param(L, 'Parent'));
    if parent ~= model && (isReference(parent) || insideReference(parent, model)), continue, end
    srcBlk = get_param(src, 'Parent');
    dstBlks = get_param(L, 'DstBlockHandle');
    dstTypesHere = strings(0);
    for d = dstBlks(dstBlks ~= -1)'
        dstTypesHere(end+1) = string(get_param(d, 'BlockType')); %#ok<AGROW>
    end
    srcType = string(get_param(srcBlk, 'BlockType'));
    if srcType == "From" || any(dstTypesHere == "Goto")
        continue % the Goto/From icon shows the tag
    end
    if any(srcType == srcTypes) || any(ismember(dstTypesHere, dstTypes))
        rows(end+1, :) = {"no-label", string(srcBlk) + " (out " + get_param(src, 'PortNumber') + ")", ...
            "name the signal"}; %#ok<AGROW>
    end
end

% overlap: per diagram
systems = unique(cellfun(@(b) string(get_param(b, 'Parent')), blocks));
for s = systems'
    here = blocks(cellfun(@(b) string(get_param(b, 'Parent')) == s, blocks));
    pos = cell2mat(cellfun(@(b) get_param(b, 'Position'), here, 'UniformOutput', false));
    for i = 1:numel(here)
        for j = i+1:numel(here)
            a = pos(i, :); c = pos(j, :);
            if a(1) < c(3) && c(1) < a(3) && a(2) < c(4) && c(2) < a(4)
                rows(end+1, :) = {"overlap", string(here{i}), "overlaps " + get_param(here{j}, 'Name')}; %#ok<AGROW>
            end
        end
    end
end

% crossing: per diagram (systems with lines, outside referenced subsystems)
lineSystems = unique(arrayfun(@(L) string(get_param(L, 'Parent')), lines));
for s = lineSystems'
    if s ~= model && (isReference(s) || insideReference(s, model)), continue, end
    rows = [rows; crossingRows(s, lines(arrayfun(@(L) string(get_param(L, 'Parent')) == s, lines)))]; %#ok<AGROW>
end

% diagonal: a segment neither horizontal nor vertical (one row per line), same diagrams
for L = lines(:)'
    s = string(get_param(L, 'Parent'));
    if s ~= model && (isReference(s) || insideReference(s, model)), continue, end
    P = get_param(L, 'Points');
    d = abs(diff(P, 1, 1));
    k = find(d(:, 1) > 1 & d(:, 2) > 1, 1);
    if ~isempty(k)
        rows(end+1, :) = {"diagonal", s, sprintf("line from %s: diagonal segment (%d, %d) -> (%d, %d)", ...
            lineSource(L), round(P(k, 1)), round(P(k, 2)), round(P(k+1, 1)), round(P(k+1, 2)))}; %#ok<AGROW>
    end
end

% description and dictionary
if isempty(get_param(model, 'Description'))
    rows(end+1, :) = {"description", model, "model Description is empty"};
end
if strcmp(get_param(model, 'BlockDiagramType'), 'model') && isempty(get_param(model, 'DataDictionary'))
    rows(end+1, :) = {"dictionary", model, ...
        "top model without a data dictionary: fine only if every value comes from the run's variables"};
end

% loops: compile + initialize with the algebraic-loop diagnostics as errors
if options.AlgebraicLoops
    rows = [rows; algebraicLoopRows(model, options.SimulationInput)];
end

issues = table(string(rows(:, 1)), string(rows(:, 2)), string(rows(:, 3)), ...
    'VariableNames', {'Rule', 'Path', 'Detail'});
fprintf('%s: %d finding(s)\n', model, height(issues));
for i = 1:height(issues)
    fprintf('  [%s] %s: %s\n', issues.Rule(i), strrep(issues.Path(i), newline, ' '), issues.Detail(i));
end
end

function rows = crossingRows(sys, lines)
% One row per pair of distinct lines of SYS that cross (or overlap along a stretch).
% A line and its branches form one tree (same root): their segments may meet.
rows = cell(0, 3);
n = numel(lines);
if n < 2, return, end
root = zeros(n, 1);
segs = cell(n, 1);
for i = 1:n
    r = lines(i);
    while get_param(r, 'LineParent') ~= -1
        r = get_param(r, 'LineParent');
    end
    root(i) = r;
    P = get_param(lines(i), 'Points');
    segs{i} = [P(1:end-1, :), P(2:end, :)];   % [x1 y1 x2 y2] per segment
end
% Physical lines that share a port are one electrical node (net): merge their trees, so wires
% drawn over each other on the same node are not reported.
trees = unique(root);
net = 1:numel(trees);
ports = cell(numel(trees), 1);
for i = 1:n
    t = find(trees == root(i));
    p = [get_param(lines(i), 'SrcPortHandle'), get_param(lines(i), 'DstPortHandle')'];
    ports{t} = [ports{t}, p(p ~= -1)];
end
for i = 1:numel(trees)
    for j = i+1:numel(trees)
        if ~isempty(intersect(ports{i}, ports{j}))
            net(net == net(j)) = net(i);
        end
    end
end
% a physical line may end on another line (a junction): same node
treeSegsRaw = arrayfun(@(t) vertcat(segs{root == t}), trees, 'UniformOutput', false);
for i = 1:n
    if get_param(lines(i), 'SrcPortHandle') ~= -1 && all(get_param(lines(i), 'DstPortHandle') ~= -1)
        continue
    end
    P = get_param(lines(i), 'Points');
    ti = find(trees == root(i));
    for e = [P(1, :); P(end, :)]'
        for j = 1:numel(trees)
            if j == ti || net(j) == net(ti), continue, end
            S = treeSegsRaw{j};
            onSeg = any(min(S(:, 1), S(:, 3)) <= e(1) & e(1) <= max(S(:, 1), S(:, 3)) & ...
                        min(S(:, 2), S(:, 4)) <= e(2) & e(2) <= max(S(:, 2), S(:, 4)) & ...
                        abs((S(:, 3) - S(:, 1)).*(e(2) - S(:, 2)) - (S(:, 4) - S(:, 2)).*(e(1) - S(:, 1))) < 1e-9);
            if onSeg
                net(net == net(j)) = net(ti);
            end
        end
    end
end
roots = unique(net);
treeSegs = arrayfun(@(r) vertcat(segs{ismember(root, trees(net == r))}), roots, 'UniformOutput', false);
trees = arrayfun(@(r) trees(find(net == r, 1)), roots);
for i = 1:numel(trees)
    for j = i+1:numel(trees)
        [hit, where, kind] = segmentsCross(treeSegs{i}, treeSegs{j});
        if hit
            rows(end+1, :) = {"crossing", sys, sprintf("line from %s %s line from %s at (%d, %d)", ...
                lineSource(trees(i)), kind, lineSource(trees(j)), round(where(1)), round(where(2)))}; %#ok<AGROW>
        end
    end
end
end

function [hit, where, kind] = segmentsCross(A, B)
% First proper crossing (or collinear overlap of positive length) between segment sets A, B.
hit = false; where = [0 0]; kind = "";
for a = 1:size(A, 1)
    p = A(a, 1:2); q = A(a, 3:4);
    for b = 1:size(B, 1)
        r = B(b, 1:2); t = B(b, 3:4);
        d1 = orient(r, t, p); d2 = orient(r, t, q);
        d3 = orient(p, q, r); d4 = orient(p, q, t);
        if d1*d2 < 0 && d3*d4 < 0
            u = d1/(d1 - d2);
            hit = true; where = p + u*(q - p); kind = "crosses";
            return
        end
        if d1 == 0 && d2 == 0 && d3 == 0 && d4 == 0
            % collinear: overlap length along the segment direction
            dir = q - p;
            if all(dir == 0), continue, end
            dir = dir/norm(dir);
            s1 = sort([dot(p, dir), dot(q, dir)]);
            s2 = sort([dot(r, dir), dot(t, dir)]);
            lo = max(s1(1), s2(1)); hi = min(s1(2), s2(2));
            if hi - lo > 0
                hit = true; kind = "runs on top of";
                where = p + (lo - dot(p, dir))*dir;
                return
            end
        end
    end
end
end

function o = orient(a, b, c)
o = sign((b(1) - a(1))*(c(2) - a(2)) - (b(2) - a(2))*(c(1) - a(1)));
end

function s = lineSource(L)
% "Block (out n)" for a signal line, "Block" for a physical connection.
blk = get_param(L, 'SrcBlockHandle');
if blk == -1
    dst = get_param(L, 'DstBlockHandle');
    blk = dst(find(dst ~= -1, 1));
    if isempty(blk), s = "?"; return, end
end
s = string(strrep(get_param(blk, 'Name'), newline, ' '));
src = get_param(L, 'SrcPortHandle');
if src ~= -1 && strcmp(get_param(src, 'PortType'), 'outport')
    s = s + " (out " + get_param(src, 'PortNumber') + ")";
end
end

function tf = insideReference(path, model)
% True if PATH lies inside a Subsystem Reference block (audit that file separately).
tf = false;
p = string(get_param(path, 'Parent'));
while p ~= "" && p ~= model
    if strcmp(get_param(p, 'Type'), 'block') && ~isempty(get_param(p, 'ReferencedSubsystem'))
        tf = true;
        return
    end
    p = string(get_param(p, 'Parent'));
end
end

function tf = isReference(path)
tf = strcmp(get_param(path, 'Type'), 'block') && ~isempty(get_param(path, 'ReferencedSubsystem'));
end

function tf = inVariantSubsystem(b)
% True if B is a choice of a Variant Subsystem or a port of one.
p = get_param(b, 'Parent');
tf = strcmp(get_param(p, 'Type'), 'block') && strcmp(get_param(p, 'Variant'), 'on');
end

function tf = equalsLibraryDefault(b, f, v)
% True if parameter F of B still has its library value V.
tf = false;
ref = get_param(b, 'ReferenceBlock');
if isempty(ref), return, end
try
    load_system(extractBefore(string(ref), "/"));
    tf = strcmp(strtrim(string(get_param(ref, f))), v);
catch
end
end

function rows = algebraicLoopRows(model, simIn)
% Zero-length simulation with algebraic loops as errors; one row per problem found.
rows = cell(0, 3);
if strcmp(get_param(model, 'BlockDiagramType'), 'subsystem')
    rows(end+1, :) = {"loops", model, "not checked: subsystem file, check its parent model"};
    return
end
if isempty(simIn)
    simIn = Simulink.SimulationInput(model);
end
stopTime = '0';                      % zero-length run: stop at the run's own start time
for mp = simIn.ModelParameters
    if strcmp(mp.Name, 'StartTime'), stopTime = char(string(mp.Value)); end
end
simIn = simIn.setModelParameter('StopTime', stopTime, 'AlgebraicLoopMsg', 'error', ...
    'ArtificialAlgebraicLoopMsg', 'error', ...
    'OutputOption', 'RefineOutputTimes');   % extra output times would fall outside the zero-length run
msg = "";
try
    out = sim(simIn);
    if isprop(out, 'ErrorMessage') && ~isempty(out.ErrorMessage)
        msg = string(out.ErrorMessage);
    end
catch err
    msg = string(err.message);
    for c = err.cause'
        msg = msg + " " + string(c{1}.message);
    end
end
if msg == ""
    return
end
msg = regexprep(msg, '<[^>]+>', '');   % strip hyperlinks
msg = strtrim(erase(msg, "Error due to multiple causes."));
first = extractBefore(msg + newline, newline);
if strlength(first) > 200
    first = extractBefore(first, 200) + "...";
end
if contains(lower(msg), "algebraic loop")
    rows(end+1, :) = {"loops", model, "algebraic loop: " + first};
else
    rows(end+1, :) = {"loops", model, "not checked: does not compile with these variables, pass the run's SimulationInput (" + ...
        first + ")"};
end
end
