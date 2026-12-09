function T = filter_scorecard(result_dir, page)
%FILTER_SCORECARD Summary and scorecard of the observer study (compare_filters, remade 2026-12-08),
%   written into the observers page between the markers <!-- scorecard:begin --> and
%   <!-- scorecard:end -->.
%   T = filter_scorecard(result_dir, page): result_dir = a compare_filters results folder (its
%   metrics.csv: rates, sources, samplings, filters, signals, value / derivative, the whole-run
%   rms_run = sqrt(ISE/T)), page = the HTML file. Returns the table used.
%   Reference per source: the PWM-period average (y_dc) for the generator; for the variac its 360 Hz
%   average (bench case; the loop is not meant to act on the 360 Hz ripple). "KF + balance" (option 1)
%   is left out (user, 2026-12-08: it only shows the load current in its own figure).
%   The metric that picks the winner is chosen on the page (user, 2026-12-08): a switch (key "pick")
%   over the criteria below; each criterion gets its own summary and scorecard, shown by the switch.
%   1. Summary: per source and rate, the option (filter + ADC sampling) with the lowest value of the
%      criterion, its numbers, and the factor over the ADC sample on the firmware's burst.
%   2. Scorecard, one per rate (switch "srate") and criterion: every option (rows) against every
%      source x metric (columns): values (IL1 noise, step error, sqrt(ISE/T); V_HV step, sqrt(ISE/T);
%      I_load step) and derivatives (noise of dIL1/dt and of dV_HV/dt: the corners of the ramps
%      dominate the derivatives' step errors), each cell coloured by its ratio to the column's best
%      (1x green ... >= 10x red); the winner of the criterion outlined.
    arguments
        result_dir (1,1) string
        page (1,1) string
    end
    T = readtable(fullfile(result_dir, "metrics.csv"), 'TextType', 'string');
    ref = repmat("PWM period", height(T), 1);
    ref(T.source == "Variac") = "360 Hz ripple";
    T = T(T.average_over == ref & T.filter ~= "KF + balance", :);

    sources = unique(T.source, 'stable').';
    rates = unique(T.f_ctrl_kHz).';
    filters = unique(T.filter, 'stable').';
    samplings = unique(T.sampling, 'stable').';
    val = @(src, r, f, s, sig, q, col) pick(T, src, r, f, s, sig, q, col);

    % criteria that can pick the winner: tag, signal, metric column, label, unit
    crit = ["step", "IL1", "step_rmse", "I<sub>L1</sub> step error", "A"; ...
            "ise", "IL1", "rms_run", "I<sub>L1</sub> &radic;(ISE/T)", "A"; ...
            "vhv", "V_HV", "rms_run", "V<sub>HV</sub> &radic;(ISE/T)", "V"];
    % scorecard columns: signal, quantity, metric column, header
    cols = ["IL1", "value", "noise_std", "I<sub>L1</sub> noise"; "IL1", "value", "step_rmse", "I<sub>L1</sub> step"; ...
            "IL1", "value", "rms_run", "I<sub>L1</sub> &radic;(ISE/T)"; ...
            "V_HV", "value", "step_rmse", "V<sub>HV</sub> step"; "V_HV", "value", "rms_run", "V<sub>HV</sub> &radic;(ISE/T)"; ...
            "I_load", "value", "step_rmse", "I<sub>load</sub> step"; ...
            "IL1", "derivative", "noise_std", "dI<sub>L1</sub>/dt noise"; "V_HV", "derivative", "noise_std", "dV<sub>HV</sub>/dt noise"];
    nc = size(cols, 1);

    h = "<div class=""switch"" data-key=""pick"" style=""margin-top:0""><b style=""align-self:center"">Winner by:</b>";
    for j = 1:size(crit, 1)
        h = h + sprintf("<button%s data-value=""%s"">%s</button>", tern(j == 1, " class=""on""", ""), crit(j, 1), crit(j, 4));
    end
    h = h + "</div>" + newline;
    h = h + "<div class=""switch"" data-key=""srate"" style=""margin-top:0""><b style=""align-self:center"">Scorecard at:</b>";
    for r = rates
        h = h + sprintf("<button%s data-value=""%dk"">%d kHz%s</button>", tern(r == 1, " class=""on""", ""), r, r, tern(r == 1, " (firmware)", ""));
    end
    h = h + "</div>" + newline;

    for j = 1:size(crit, 1)
        h = h + sprintf("<div data-show=""pick=%s""%s>", crit(j, 1), tern(j == 1, "", " style=""display:none""")) + newline;
        % --- 1. summary ---------------------------------------------------------------------
        h = h + "<div class=""card""><table class=""summary"">" + newline + "<tr><th>LV source</th>";
        for r = rates, h = h + "<th>" + r + " kHz" + tern(r == 1, " (firmware)", "") + "</th>"; end
        h = h + "</tr>" + newline;
        win = strings(numel(sources), numel(rates), 2);
        for i = 1:numel(sources)
            src = sources(i);
            h = h + "<tr><td><b>" + src + "</b>" + tern(src == "Variac", "<br><span class=""muted"">vs 360 Hz average</span>", "") + "</td>";
            for ir = 1:numel(rates)
                r = rates(ir);
                best = inf;  bf = "";  bs = "";
                for f = filters
                    for s = samplings
                        v = val(src, r, f, s, crit(j, 2), "value", crit(j, 3));
                        if v < best, best = v;  bf = f;  bs = s; end
                    end
                end
                win(i, ir, :) = [bf, bs];
                base = val(src, r, "ADC", "burst", crit(j, 2), "value", crit(j, 3));
                h = h + sprintf("<td><div class=""best-name"">%s</div><div class=""muted"">%s</div>" + ...
                    "<div class=""best-num"" style=""background:%s"">%s %.3g %s</div>" + ...
                    "<div class=""muted"">%.1f&times; better than the ADC sample (%.3g %s)<br>I<sub>L1</sub> step %.3g A &middot; " + ...
                    "&radic;(ISE/T) %.3g A &middot; V<sub>HV</sub> &radic;(ISE/T) %.3g V</div></td>", ...
                    bf, bs, ratio_colour(1), crit(j, 4), best, crit(j, 5), base/best, base, crit(j, 5), ...
                    val(src, r, bf, bs, "IL1", "value", "step_rmse"), val(src, r, bf, bs, "IL1", "value", "rms_run"), ...
                    val(src, r, bf, bs, "V_HV", "value", "rms_run"));
            end
            h = h + "</tr>" + newline;
        end
        h = h + "</table></div>" + newline + "<h3>2. Scorecard: every option</h3>" + newline;

        % --- 2. scorecard per rate ------------------------------------------------------------
        for ir = 1:numel(rates)
            r = rates(ir);
            h = h + sprintf("<div class=""card scorecard"" data-show=""srate=%dk""%s><table>", r, tern(r == 1, "", " style=""display:none""")) + newline;
            h = h + "<tr><th rowspan=""2"">Filter</th><th rowspan=""2"">ADC</th>";
            for src = sources, h = h + "<th colspan=""" + nc + """ class=""grp"">" + src + "</th>"; end
            h = h + "</tr><tr>";
            for src = sources
                for c = 1:nc, h = h + "<th>" + cols(c, 4) + "</th>"; end
            end
            h = h + "</tr>" + newline;
            colbest = zeros(numel(sources), nc);
            for i = 1:numel(sources)
                for c = 1:nc
                    v = arrayfun(@(f) arrayfun(@(s) val(sources(i), r, f, s, cols(c, 1), cols(c, 2), cols(c, 3)), samplings), filters, 'UniformOutput', false);
                    colbest(i, c) = min([v{:}]);
                end
            end
            kc = find(cols(:, 1) == crit(j, 2) & cols(:, 2) == "value" & cols(:, 3) == crit(j, 3));   % the criterion's column
            for f = filters
                for s = samplings
                    h = h + "<tr>" + tern(s == samplings(1), "<td rowspan=""" + numel(samplings) + """>" + f + "</td>", "") + ...
                        "<td class=""muted"">" + replace(s, "DMA 40 kHz mean", "DMA mean") + "</td>";
                    for i = 1:numel(sources)
                        for c = 1:nc
                            v = val(sources(i), r, f, s, cols(c, 1), cols(c, 2), cols(c, 3));
                            if isnan(v)
                                h = h + "<td class=""na"">&ndash;</td>";
                                continue
                            end
                            q = v/colbest(i, c);
                            cls = tern(c == kc && f == win(i, ir, 1) && s == win(i, ir, 2), " class=""top""", "");
                            h = h + sprintf("<td%s style=""background:%s"" title=""%.3g (%.1f&times; the best)"">%s</td>", ...
                                            cls, ratio_colour(q), v, q, num(v));
                        end
                    end
                    h = h + "</tr>" + newline;
                end
            end
            h = h + "</table></div>" + newline;
        end
        h = h + "</div>" + newline;
    end

    html = fileread(page);
    a = strfind(html, '<!-- scorecard:begin -->');  b = strfind(html, '<!-- scorecard:end -->');
    assert(isscalar(a) && isscalar(b) && b > a, "filter_scorecard: markers not found in %s.", page);
    a = a + strlength('<!-- scorecard:begin -->');
    html = [html(1:a - 1), newline, char(h), html(b:end)];
    fid = fopen(page, 'w', 'n', 'UTF-8');  fwrite(fid, unicode2native(html, 'UTF-8'));  fclose(fid);
end

function v = pick(T, src, r, f, s, sig, q, col)
    k = T.source == src & T.f_ctrl_kHz == r & T.filter == f & T.sampling == s & T.signal == sig & T.quantity == q;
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

function out = tern(c, a, b)
    if c, out = a; else, out = b; end
end
