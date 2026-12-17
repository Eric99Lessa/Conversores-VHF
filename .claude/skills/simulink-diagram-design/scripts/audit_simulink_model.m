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
%     through-block  a line that runs through a block (more than 3 px inside its rectangle)
%     misaligned     a line between facing ports at almost the same height (a small step): an
%                    unbranched line up to 40 px off, one branch of a branched line up to 10 px.
%                    Lines from or to the top / bottom of a block and feedback don't count.
%                    Also parallel channels, whatever the step: two or more ports of one block,
%                    each joined to its own block of the same kind (e.g. one ADC per signal)
%     text-overlap   text drawn over other text or over a block (sizes estimated from the number of
%                    characters): port labels over the name inside the block (referenced file,
%                    MATLAB function, active variant choice) or over the opposite label, a value
%                    wider than its block, a block name over another block or name (or less than 4 px beside it)
%     variant-layout choices of a Variant Subsystem not in one column of equal blocks (at least
%                    100 x 50 px, even gaps) between the inports (left) and the outports (right),
%                    ports in number order and centred on the column, nothing on an annotation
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

% through-block: line segments against the block rectangles, per diagram
parents = string(get_param(blocks, 'Parent'));
for L = lines(:)'
    s = string(get_param(L, 'Parent'));
    if s ~= model && (isReference(s) || insideReference(s, model)), continue, end
    here = blocks(parents == s);
    P = get_param(L, 'Points');
    for k = 1:numel(here)
        p = get_param(here{k}, 'Position') + [3 3 -3 -3];
        lo = min(P(1:end-1, :), P(2:end, :)); hi = max(P(1:end-1, :), P(2:end, :));
        if any(lo(:, 1) < p(3) & hi(:, 1) > p(1) & lo(:, 2) < p(4) & hi(:, 2) > p(2))
            rows(end+1, :) = {"through-block", s, sprintf("line from %s runs through %s", ...
                lineSource(rootLine(L)), strrep(get_param(here{k}, 'Name'), newline, ' '))}; %#ok<AGROW>
        end
    end
end

% misaligned: from the source end of a line to each of its ends, same diagrams
for L = lines(:)'
    s = string(get_param(L, 'Parent'));
    if s ~= model && (isReference(s) || insideReference(s, model)), continue, end
    dy = smallStep(L);
    if dy ~= 0
        dst = get_param(L, 'DstBlockHandle');
        rows(end+1, :) = {"misaligned", s, sprintf("line from %s to %s: ports %+d px apart in height", ...
            lineSource(rootLine(L)), strrep(get_param(dst(1), 'Name'), newline, ' '), dy)}; %#ok<AGROW>
    end
end

% misaligned, parallel channels: ports of one block joined to single-port blocks
for k = 1:numel(blocks)
    rows = [rows; parallelRows(blocks{k})]; %#ok<AGROW>
end

% text-overlap: inside each block, then the block names of each diagram
for k = 1:numel(blocks)
    for f = innerTextFaults(blocks{k})'
        rows(end+1, :) = {"text-overlap", string(blocks{k}), f}; %#ok<AGROW>
    end
end
for s = unique(parents)'
    for f = nameFaults(blocks(parents == s))'
        rows(end+1, :) = {"text-overlap", s, f}; %#ok<AGROW>
    end
end

% variant-layout: every Variant Subsystem
for k = 1:numel(blocks)
    b = blocks{k};
    if strcmp(get_param(b, 'BlockType'), 'SubSystem') && strcmp(get_param(b, 'Variant'), 'on') && ~isReference(b)
        faults = variantFaults(b);
        for f = faults(:)'
            rows(end+1, :) = {"variant-layout", string(b), f}; %#ok<AGROW>
        end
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
    root(i) = rootLine(lines(i));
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

function r = rootLine(L)
% The trunk of a branched line (L itself if it has no parent).
r = L;
while get_param(r, 'LineParent') ~= -1
    r = get_param(r, 'LineParent');
end
end

function dy = smallStep(L)
% Height difference between the ends of a line (from its trunk's start) when it is a small step
% between facing ports; 0 otherwise.
dy = 0;
dst = get_param(L, 'DstPortHandle');
r = rootLine(L);
if isempty(dst) || dst(1) == -1 || get_param(r, 'SrcPortHandle') == -1, return, end
A = get_param(r, 'Points');
B = get_param(L, 'Points');
span = B(end, :) - A(1, :);
if abs(span(1)) <= 1, return, end             % straight down or up
if portSide(get_param(r, 'SrcPortHandle')) ~= sign(span(1)) || portSide(dst(1)) ~= -sign(span(1))
    return                                    % top / bottom ports, or ports facing away (feedback)
end
if r == L, limit = 40; else, limit = 10; end
if abs(span(2)) > 1 && abs(span(2)) <= limit, dy = round(span(2)); end
end

function rows = parallelRows(b)
% Ports of block B, each joined by an unbranched line to a block whose only port on that side it is:
% two or more to blocks of the same kind are parallel channels, which must all be level (one row per
% line that is not).
rows = cell(0, 3);
ph = get_param(b, 'PortHandles');
for side = ["Outport", "Inport"]
    dy = zeros(0, 1); other = strings(0, 1); kind = strings(0, 1);
    for h = ph.(side)
        L = get_param(h, 'Line');
        if L == -1 || ~isempty(get_param(L, 'LineChildren')), continue, end
        if side == "Outport", far = get_param(L, 'DstPortHandle'); back = "Inport";
        else, far = get_param(L, 'SrcPortHandle'); back = "Outport"; end
        if numel(far) ~= 1 || far == -1, continue, end
        farBlock = get_param(far, 'Parent');
        farPorts = get_param(farBlock, 'PortHandles');
        a = get_param(h, 'Position'); c = get_param(far, 'Position');
        if numel(farPorts.(back)) ~= 1 || portSide(h) ~= sign(c(1) - a(1)) || portSide(far) ~= -sign(c(1) - a(1))
            continue
        end
        dy(end+1, 1) = round(c(2) - a(2)); %#ok<AGROW>
        kind(end+1, 1) = string(get_param(farBlock, 'BlockType')) + get_param(farBlock, 'ReferenceBlock'); %#ok<AGROW>
        other(end+1, 1) = strrep(string(get_param(farBlock, 'Name')), newline, " "); %#ok<AGROW>
    end
    for i = find(abs(dy') > 40 & sum(kind == kind', 1) > 1)                % smaller steps: smallStep reports them
        rows(end+1, :) = {"misaligned", string(b), sprintf("parallel channels: %s is %+d px from its port in height", ...
            other(i), dy(i))}; %#ok<AGROW>
    end
end
end

function faults = innerTextFaults(b)
% Text inside block B that overlaps or does not fit (strings).
faults = strings(0, 1);
p = get_param(b, 'Position'); w = p(3) - p(1);
type = string(get_param(b, 'BlockType'));
value = "";
if type == "Constant", value = string(get_param(b, 'Value'));
elseif type == "FromWorkspace", value = string(get_param(b, 'VariableName'));
elseif type == "ToWorkspace", value = "out." + get_param(b, 'VariableName'); end
if value ~= "" && textWidth(value) > w
    faults(end+1, 1) = sprintf("'%s' is wider than the block (about %d px in %d)", value, round(textWidth(value)), w);
end
if type ~= "SubSystem", return, end

% port labels: [x1 y1 x2 y2], inside the left or right edge
[label, box] = portLabels(b, p);

% the name drawn inside the block and the height of its centre
inner = ""; y = NaN;
if string(get_param(b, 'SFBlockType')) == "MATLAB Function"
    chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', b);
    if ~isempty(chart)
        inner = string(regexp(chart(1).Script, 'function\s+(?:[^=\n]*=\s*)?(\w+)', 'tokens', 'once'));
        y = (p(2) + p(4))/2 + 16;
    end
elseif isReference(b) && isempty(get_param(b, 'MaskDisplay'))
    inner = string(get_param(b, 'ReferencedSubsystem')); y = p(2) + 16;
elseif string(get_param(b, 'Variant')) == "on"
    inner = string(get_param(b, 'ActiveVariantBlock')); inner = regexprep(inner, '^.*/', ''); y = p(2) + 10;
end
if ~isempty(inner) && strlength(inner) > 0
    c = (p(1) + p(3))/2; h = textWidth(inner)/2;
    if 2*h > w, faults(end+1, 1) = "'" + inner + "' is wider than the block"; end
    hit = boxesMeet([c-h, y-5, c+h, y+5], box);
    if any(hit), faults(end+1, 1) = "port label over the name '" + inner + "': " + strjoin(label(hit), ", "); end
end
for i = 1:numel(label)
    hit = boxesMeet(box(i, :), box(i+1:end, :));
    if any(hit), faults(end+1, 1) = "port labels overlap: " + label(i) + ", " + strjoin(label(i + find(hit)), ", "); end %#ok<AGROW>
end
end

function [label, box] = portLabels(b, p)
% Labels of the signal ports on the left / right edge of subsystem B and their rectangles.
label = strings(0, 1); box = zeros(0, 4);
if string(get_param(b, 'ShowPortLabels')) == "none", return, end
ph = get_param(b, 'PortHandles');
for side = ["Inport", "Outport"]
    in = find_system(b, 'MatchFilter', @Simulink.match.allVariants, 'LookUnderMasks', 'all', ...
        'FollowLinks', 'on', 'SearchDepth', 1, 'BlockType', side);
    for i = 1:numel(in)
        n = str2double(get_param(in{i}, 'Port'));
        if n > numel(ph.(side)), continue, end
        at = portSide(ph.(side)(n));
        if at == 0, continue, end
        q = get_param(ph.(side)(n), 'Position');
        t = string(get_param(in{i}, 'Name'));
        if at < 0, x = p(1) + 4 + [0 textWidth(t)]; else, x = p(3) - 4 - [textWidth(t) 0]; end
        label(end+1, 1) = t; %#ok<AGROW>
        box(end+1, :) = [x(1), q(2)-5, x(2), q(2)+5]; %#ok<AGROW>
    end
end
end

function faults = nameFaults(in)
% Shown names (above or below their block) of the blocks IN of one diagram over a block or a name.
faults = strings(0, 1);
pos = reshape(cell2mat(get_param(in, 'Position')), [], 4);
name = strrep(string(get_param(in, 'Name')), newline, " ");
shown = string(get_param(in, 'ShowName')) == "on" & ismember(string(get_param(in, 'Orientation')), ["right", "left"]);
shown = shown & ~ismember(string(get_param(in, 'BlockType')), ["EnablePort", "TriggerPort"]);
shown = shown & ~(string(get_param(in, 'HideAutomaticName')) == "on" & ~cellfun(@isempty, regexp(cellstr(name), ...
    '^(Ground|Solver Configuration|Clock)\d*$', 'once')));
box = NaN(numel(in), 4);
for i = find(shown')
    c = (pos(i, 1) + pos(i, 3))/2; h = textWidth(name(i))/2;
    if string(get_param(in{i}, 'NamePlacement')) == "normal", y = pos(i, 4) + [5 15]; else, y = pos(i, 2) - [15 5]; end
    box(i, :) = [c-h-2, y(1), c+h+2, y(2)];   % with the 2 px in pos: 4 px clear of a block or name at its side
end
for i = find(shown')
    hit = boxesMeet(box(i, :), pos + [-2 0 2 0]); hit(i) = false;
    if any(hit), faults(end+1, 1) = "name '" + name(i) + "' over block " + strjoin(name(hit), ", "); end %#ok<AGROW>
    hit = boxesMeet(box(i, :), box); hit(1:i) = false;
    if any(hit), faults(end+1, 1) = "name '" + name(i) + "' over name '" + strjoin(name(hit), "', '") + "'"; end %#ok<AGROW>
end
end

function w = textWidth(t)
% Estimated width in px of text T at the default 10 pt font (measured on the prints: 4.8-5.5 px per character).
w = 5.2*strlength(t);
end

function hit = boxesMeet(a, B)
% Rows of B ([x1 y1 x2 y2]) that overlap rectangle A.
hit = a(1) < B(:, 3) & B(:, 1) < a(3) & a(2) < B(:, 4) & B(:, 2) < a(4);
end

function side = portSide(port)
% 1: the port is on the right of its block, -1: on the left, 0: on its top or bottom.
x = get_param(port, 'Position');
p = get_param(get_param(port, 'Parent'), 'Position');
side = (x(1) >= p(3)) - (x(1) <= p(1));
end

function faults = variantFaults(v)
% Layout faults of the diagram of Variant Subsystem V (strings).
faults = strings(0, 1);
in = find_system(v, 'MatchFilter', @Simulink.match.allVariants, 'LookUnderMasks', 'all', ...
    'SearchDepth', 1, 'Type', 'Block');
in = in(~strcmp(in, v));
type = string(get_param(in, 'BlockType'));
isIn = type == "Inport"; isOut = type == "Outport"; isPhys = type == "PMIOPort";
pos = reshape(cell2mat(get_param(in, 'Position')), [], 4);
name = strrep(string(get_param(in, 'Name')), newline, " ");
choice = find(~isIn & ~isOut & ~isPhys);
if isempty(choice), return, end
[~, order] = sort(pos(choice, 2)); choice = choice(order);
P = pos(choice, :); wh = P(:, 3:4) - P(:, 1:2);
if any(P(:, 1) ~= mode(P(:, 1)))
    faults(end+1) = "not in the column of the other choices: " + strjoin(name(choice(P(:, 1) ~= mode(P(:, 1)))), ", ");
end
if size(unique(wh, 'rows'), 1) > 1
    faults(end+1) = "choices of different sizes: " + strjoin(name(choice) + " " + wh(:, 1) + "x" + wh(:, 2), ", ");
end
if any(wh(:, 1) < 100 | wh(:, 2) < 50)
    faults(end+1) = "choices smaller than 100 x 50 px: " + strjoin(name(choice(wh(:, 1) < 100 | wh(:, 2) < 50)), ", ");
end
gaps = P(2:end, 2) - P(1:end-1, 4);
if any(gaps < 0) || numel(unique(gaps)) > 1
    faults(end+1) = "uneven gaps between the choices: " + strjoin(string(gaps'), ", ") + " px";
end
centre = (min(P(:, 2)) + max(P(:, 4)))/2;
for side = ["inports", "outports", "physical ports"]
    switch side
        case "inports",  k = find(isIn);   out = pos(k, 3) > min(P(:, 1));
        case "outports", k = find(isOut);  out = pos(k, 1) < max(P(:, 3));
        otherwise,       k = find(isPhys); out = pos(k, 3) > min(P(:, 1)) & pos(k, 1) < max(P(:, 3));
    end
    if isempty(k), continue, end
    if any(out), faults(end+1) = side + " inside the column of the choices: " + strjoin(name(k(out)), ", "); end %#ok<AGROW>
    [~, byNumber] = sort(str2double(string(get_param(in(k), 'Port'))));
    y = pos(k(byNumber), 2);
    if any(diff(y) <= 0), faults(end+1) = side + " not in port-number order, top to bottom"; end %#ok<AGROW>
    off = (min(pos(k, 2)) + max(pos(k, 4)))/2 - centre;
    if abs(off) > 10, faults(end+1) = side + " not centred on the choices (" + round(off) + " px)"; end %#ok<AGROW>
end
notes = find_system(v, 'MatchFilter', @Simulink.match.allVariants, 'LookUnderMasks', 'all', ...
    'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation');
for a = notes(:)'
    q = get_param(a, 'Position');
    if numel(q) < 4, continue, end
    hit = pos(:, 1) < q(3) & q(1) < pos(:, 3) & pos(:, 2) < q(4) & q(2) < pos(:, 4);
    if any(hit), faults(end+1) = "on top of an annotation: " + strjoin(name(hit), ", "); end %#ok<AGROW>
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
