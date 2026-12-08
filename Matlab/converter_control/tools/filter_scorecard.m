function T = filter_scorecard(result_dirs, page)
%FILTER_SCORECARD Summary and scorecard of the filter study (compare_filters runs), written into the
%   observers page between the markers <!-- scorecard:begin --> and <!-- scorecard:end -->.
%   T = filter_scorecard(result_dirs, page): result_dirs = folders of compare_filters runs (each with
%   metrics.csv; the rate from the folder name's "_<N>kHz" suffix, 1 kHz without one), page = the HTML
%   file. Returns the merged table (also written to the first folder's parent as
%   filters_scorecard.csv).
%   Reference per source: the PWM-period average (y_dc), the variac's 360 Hz average (the loop is not
%   meant to act on the 360 Hz ripple). "Best" = the lowest current step error (RMS error of IL1 during
%   each ramp and the 10 ms after it: lag, noise and bias together; user, 2026-12-07).
%   1. Summary: per source and rate, the option (filter + ADC sampling) with the lowest IL1 step
%      error, its numbers, and the factor over the per-signal Kalman on the firmware's burst.
%   2. Scorecard, one per rate: every option (rows) against every source x metric (columns), each
%      cell coloured by its ratio to the column's best (1x green ... >= 10x red).
    arguments
        result_dirs (1,:) string
        page (1,1) string
    end
    T = table();
    for d = result_dirs
        m = readtable(fullfile(d, "metrics.csv"), 'TextType', 'string');
        tok = regexp(d, "_(\d)kHz$", 'tokens', 'once');
        rate = 1;
        if ~isempty(tok), rate = str2double(tok); end
        m.rate = repmat(rate, height(m), 1);
        T = [T; m]; %#ok<AGROW>
    end
    ref = repmat("PWM period", height(T), 1);
    ref(T.source == "Variac") = "360 Hz ripple";
    T = T(T.average_over == ref, :);
    writetable(T, fullfile(fileparts(result_dirs(1)), "filters_scorecard.csv"));

    sources = ["DC", "Generator", "Variac"];
    rates = unique(T.rate).';
    filters = unique(T.filter, 'stable').';
    samplings = unique(T.sampling, 'stable').';
    val = @(src, r, f, s, sig, col) pick(T, src, r, f, s, sig, col);

    % --- 1. summary --------------------------------------------------------------------------
    h = "<div class=""card""><table class=""summary"">" + newline + "<tr><th>LV source</th>";
    for r = rates, h = h + "<th>" + r + " kHz" + tern(r == 1, " (firmware)", "") + "</th>"; end
    h = h + "</tr>" + newline;
    for src = sources
        h = h + "<tr><td><b>" + src + "</b>" + tern(src == "Variac", "<br><span class=""muted"">vs 360 Hz average</span>", "") + "</td>";
        for r = rates
            best = inf;  bf = "";  bs = "";
            for f = filters
                for s = samplings
                    v = val(src, r, f, s, "IL1", "step_rmse");
                    if v < best, best = v;  bf = f;  bs = s; end
                end
            end
            base = val(src, r, "Kalman", "burst", "IL1", "step_rmse");
            gain = base/best;
            h = h + sprintf("<td><div class=""best-name"">%s</div><div class=""muted"">%s</div>" + ...
                "<div class=""best-num"" style=""background:%s"">I<sub>L1</sub> step %.2f A</div>" + ...
                "<div class=""muted"">%.1f&times; better than per-signal Kalman (%.2f A)<br>bias %+.2f A &middot; V<sub>LV</sub> %.2f V &middot; V<sub>HV</sub> %.2f V</div></td>", ...
                label(bf), bs, ratio_colour(1), best, gain, base, val(src, r, bf, bs, "IL1", "bias"), ...
                val(src, r, bf, bs, "V_LV", "step_rmse"), val(src, r, bf, bs, "V_HV", "step_rmse"));
        end
        h = h + "</tr>" + newline;
    end
    h = h + "</table></div>" + newline;

    % --- 2. scorecard per rate ---------------------------------------------------------------
    cols = ["IL1", "noise_std", "I<sub>L1</sub> noise"; "IL1", "step_rmse", "I<sub>L1</sub> step"; ...
            "V_LV", "step_rmse", "V<sub>LV</sub> step"; "V_HV", "step_rmse", "V<sub>HV</sub> step"];
    h = h + "<h3>2. Scorecard: every option</h3>" + newline;
    h = h + "<div class=""switch"" data-key=""rate"" style=""margin-top:0""><b style=""align-self:center"">Scorecard at:</b>";
    for r = rates
        h = h + sprintf("<button%s data-value=""%dk"">%d kHz%s</button>", tern(r == 1, " class=""on""", ""), r, r, tern(r == 1, " (firmware)", ""));
    end
    h = h + "</div>" + newline;
    for r = rates
        h = h + sprintf("<div class=""card scorecard"" data-show=""rate=%dk""%s><table>", r, tern(r == 1, "", " style=""display:none""")) + newline;
        h = h + "<tr><th rowspan=""2"">Filter</th><th rowspan=""2"">ADC</th>";
        for src = sources, h = h + "<th colspan=""" + size(cols, 1) + """ class=""grp"">" + src + "</th>"; end
        h = h + "</tr><tr>";
        for src = sources
            for c = 1:size(cols, 1), h = h + "<th>" + cols(c, 3) + "</th>"; end
        end
        h = h + "</tr>" + newline;
        % column bests
        colbest = zeros(numel(sources), size(cols, 1));
        for i = 1:numel(sources)
            for c = 1:size(cols, 1)
                v = arrayfun(@(f) arrayfun(@(s) val(sources(i), r, f, s, cols(c, 1), cols(c, 2)), samplings), filters, 'UniformOutput', false);
                colbest(i, c) = min([v{:}]);
            end
        end
        for f = filters
            for s = samplings
                h = h + "<tr>" + tern(s == samplings(1), "<td rowspan=""" + numel(samplings) + """>" + label(f) + "</td>", "") + "<td class=""muted"">" + replace(s, "DMA 40 kHz mean", "DMA mean") + "</td>";
                for i = 1:numel(sources)
                    for c = 1:size(cols, 1)
                        v = val(sources(i), r, f, s, cols(c, 1), cols(c, 2));
                        if isnan(v)
                            h = h + "<td class=""na"">&ndash;</td>";
                            continue
                        end
                        q = v/colbest(i, c);
                        cls = tern(c == 2 && q == 1, " class=""top""", "");
                        h = h + sprintf("<td%s style=""background:%s"" title=""%.3g (%.1f&times; the best)"">%s</td>", ...
                                        cls, ratio_colour(q), v, q, num(v));
                    end
                end
                h = h + "</tr>" + newline;
            end
        end
        h = h + "</table></div>" + newline;
    end

    html = fileread(page);
    a = strfind(html, '<!-- scorecard:begin -->');  b = strfind(html, '<!-- scorecard:end -->');
    assert(isscalar(a) && isscalar(b) && b > a, "filter_scorecard: markers not found in %s.", page);
    a = a + strlength('<!-- scorecard:begin -->');
    html = [html(1:a - 1), newline, char(h), html(b:end)];
    fid = fopen(page, 'w');  fwrite(fid, html, 'char');  fclose(fid);
end

function v = pick(T, src, r, f, s, sig, col)
    k = T.source == src & T.rate == r & T.filter == f & T.sampling == s & T.signal == sig;
    v = NaN;
    if any(k), v = T.(col)(find(k, 1)); end
end

function c = ratio_colour(q)
%RATIO_COLOUR Background for a ratio to the best: hue 120 (green) at 1x to 0 (red) at >= 10x, log scale;
%   translucent, so it reads in the day and night themes.
    hue = 120*(1 - min(max(log10(q), 0), 1));
    c = sprintf("hsla(%.0f, 75%%, 45%%, 0.30)", hue);
end

function s = num(v)
    if abs(v) >= 10, s = sprintf("%.0f", v);
    elseif abs(v) >= 1, s = sprintf("%.1f", v);
    else, s = sprintf("%.2f", v);
    end
end

function s = label(f)
    names = dictionary(["ADC", "Kalman"], ["ADC sample", "Kalman per signal"]);
    if isKey(names, f)
        s = names(f);
    else
        s = replace(f, "Model Kalman", "Model-based Kalman");
    end
end

function out = tern(c, a, b)
    if c, out = a; else, out = b; end
end
