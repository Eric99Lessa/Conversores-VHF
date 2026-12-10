function dcm_plot_case(S, c, out, docs, here)
%DCM_PLOT_CASE Figures of one case of run_dcm_study: averaged values and waveforms.
%   <case>_avg.png: period means of phase 1's current and of the load-side voltage, Simscape (black)
%   and the models; <case>_inst.png: phase 1's current in the transient and final windows;
%   <case>_idle.png: the fraction of each period the phases are idle (exact model) against the
%   predicted one (harmonic model, edge predictor). Saved to out and, with docs, to docs/img.
%   Figures invisible (batch), MATLAB's default colours, black for the reference.

    R = S.R;
    show = ["avg_ccm", "avg_dcm", "h12_ccm", "h12_edge", "gssam"];
    names = struct('exact', "exact switched", 'avg_ccm', "averaged CCM", 'avg_dcm', "averaged DCM (Sun)", ...
                   'h12_ccm', "harmonic 12, CCM", 'h12_avg', "harmonic 12, DCM avg.", ...
                   'h12_edge', "harmonic 12, DCM edge", 'h6_edge', "harmonic 6, DCM edge", 'gssam', "project GSSAM 12");
    files = strings(0);
    co = get(groot, 'defaultAxesColorOrder');           % one fixed default colour per model
    clr = struct('avg_ccm', co(1, :), 'avg_dcm', co(2, :), 'h12_ccm', co(3, :), 'h12_edge', co(4, :), ...
                 'gssam', co(5, :), 'exact', co(6, :), 'h12_avg', co(7, :));

    % --- averaged values
    f = figure('Visible', 'off', 'Position', [0 0 1100 650]);
    tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact');
    ylab = ["I_{L1} mean (A)", "V_{" + S.side + "} mean (V)"];
    for j = 1:2
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        col = 1;  if j == 2, col = 4; end
        plot(ax, S.tc*1e3, S.Ysw(:, col), 'k', 'LineWidth', 2.2, 'DisplayName', "Simscape");
        for m = show
            r = R.(m);
            if j == 1, y = r.IL_dc(:, 1); else, y = r.V_dc; end
            plot(ax, r.t_dc*1e3, y, 'LineWidth', 1.2, 'Color', clr.(m), 'DisplayName', names.(m));
        end
        xlim(ax, [10 60]); ylabel(ax, ylab(j));
        if j == 1, lg = legend(ax); lg.Layout.Tile = 'east'; end
    end
    xlabel(tl, 't (ms)'); title(tl, c.label + "  —  period means");
    files(end + 1) = c.name + "_avg.png";
    save_fig(f, files(end));

    % --- waveforms
    f = figure('Visible', 'off', 'Position', [0 0 1100 420]);
    tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
    wins = [0.0235 0.024; 0.0995 0.1];
    ttl = ["after the step", "final"];
    for j = 1:2
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        k = S.sw_t >= wins(j, 1) & S.sw_t <= wins(j, 2);
        plot(ax, S.sw_t(k)*1e3, S.sw_IL(k, 1), 'k', 'LineWidth', 2.2, 'DisplayName', "Simscape");
        for m = ["exact", "h12_ccm", "h12_edge", "gssam"]
            r = R.(m);
            k = r.win.t >= wins(j, 1) & r.win.t <= wins(j, 2);
            plot(ax, r.win.t(k)*1e3, r.win.IL(k, 1), 'LineWidth', 1.2, 'Color', clr.(m), 'DisplayName', names.(m));
        end
        xlim(ax, wins(j, :)*1e3); title(ax, ttl(j)); ylabel(ax, "I_{L1} (A)");
        if j == 1, lg = legend(ax); lg.Layout.Tile = 'south'; lg.NumColumns = 5; end
    end
    xlabel(tl, 't (ms)'); title(tl, c.label + "  —  phase 1 current");
    files(end + 1) = c.name + "_inst.png";
    save_fig(f, files(end));

    % --- idle fraction
    f = figure('Visible', 'off', 'Position', [0 0 1100 300]);
    ax = axes(f); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, R.exact.t_avg*1e3, R.exact.idle(:, 1), 'k', 'LineWidth', 2, 'DisplayName', "exact switched (phase 1)");
    plot(ax, R.h12_edge.t_dc*1e3, R.h12_edge.idle(:, 1), 'LineWidth', 1.2, 'Color', clr.h12_edge, 'DisplayName', "harmonic 12, edge (predicted)");
    plot(ax, R.h12_avg.t_dc*1e3, R.h12_avg.idle(:, 1), 'LineWidth', 1.2, 'Color', clr.h12_avg, 'DisplayName', "harmonic 12, avg. (predicted)");
    xlim(ax, [0 100]); ylim(ax, [0 1]); xlabel(ax, 't (ms)'); ylabel(ax, "idle fraction of T");
    legend(ax, 'Location', 'eastoutside'); title(ax, c.label + "  —  zero-current time per period");
    files(end + 1) = c.name + "_idle.png";
    save_fig(f, files(end));

    function save_fig(f, name)
        exportgraphics(f, fullfile(out, name), 'Resolution', 110);
        if docs
            copyfile(fullfile(out, name), fullfile(here, "docs", "img", name));
        end
        close(f);
    end
end
