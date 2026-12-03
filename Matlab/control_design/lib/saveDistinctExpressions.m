function files = saveDistinctExpressions(exprs, labels, group, base_name, output_name)
%SAVEDISTINCTEXPRESSIONS Write one matlabFunction file per distinct expression.
%   files = SAVEDISTINCTEXPRESSIONS(exprs, labels, group, base_name, output_name)
%   exprs: cell array of symbolic expressions, one per case; labels: string
%   array with the name of each case (e.g. ["Boost" "Buck" "BuckBidirectional"]).
%   Cases whose expressions are equal (same variables, difference simplifies to
%   0) share one file:
%     all cases equal       generated/<group>/<base_name>.m
%     otherwise, per group  generated/<group>/<base_name>_<label1>_<label2>....m
%   output_name is the name of the function's output. Returns the file names.

    arguments
        exprs cell
        labels (1,:) string
        group (1,1) string
        base_name (1,1) string
        output_name (1,1) string
    end

    n = numel(exprs);
    group_of = zeros(1, n);
    distinct = {};
    for i = 1:n
        for g = 1:numel(distinct)
            if same_expression(exprs{i}, distinct{g})
                group_of(i) = g;
                break
            end
        end
        if group_of(i) == 0
            distinct{end + 1} = exprs{i}; %#ok<AGROW>
            group_of(i) = numel(distinct);
        end
    end

    files = strings(1, numel(distinct));
    for g = 1:numel(distinct)
        cases = labels(group_of == g);
        name = base_name;
        if numel(distinct) > 1
            name = base_name + "_" + strjoin(cases, "_");
        end
        files(g) = generated_file(group, name);
        matlabFunction(distinct{g}, 'Outputs', {char(output_name)}, 'File', files(g), 'Optimize', false);
        fprintf("  %s.m: %s\n", name, strjoin(cases, ", "));
    end
end

function same = same_expression(a, b)
    same = isequal(size(a), size(b)) && isequal(symvar(a), symvar(b)) && ...
           all(isAlways(simplify(a - b) == 0, Unknown="false"), 'all');
end
