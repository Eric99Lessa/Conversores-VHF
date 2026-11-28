function fig = plot_gssam_errors(metrics)
%PLOT_GSSAM_ERRORS Errors versus approximation order (from compare_gssam).
%   Left: ripple error (y - y_dc) in the initial, step and final windows,
%   % of the switching ripple. Right: DC (averaged model) error.
    fig = figure('Name', 'GSSAM - error vs order');
    tl = tiledlayout(1, 2, 'TileSpacing', 'compact');
    title(tl, 'Accuracy versus approximation order');

    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    series = {'ripple_init_err_IL', 'o:', 'I_{L1} initial'; 'ripple_init_err_Vout', 's:', 'V_{out} initial'; ...
              'ripple_step_err_IL', 'o--', 'I_{L1} after step'; 'ripple_step_err_Vout', 's--', 'V_{out} after step'; ...
              'ripple_final_err_IL', 'o-', 'I_{L1} final'; 'ripple_final_err_Vout', 's-', 'V_{out} final'; ...
              'change_IL', 'd-.', 'I_{L1} change vs previous order'};
    colors = lines(2);
    for s = 1:size(series, 1)
        c = colors(1 + contains(series{s, 1}, 'Vout'), :);
        if series{s, 1} == "change_IL", c = [0.3 0.3 0.3]; end
        plot(ax, metrics.order, metrics.(series{s, 1}), series{s, 2}, 'Color', c, 'LineWidth', 1.5, ...
             'DisplayName', series{s, 3});
    end
    set(ax, 'YScale', 'log'); xticks(ax, unique(metrics.order));
    xlabel(ax, 'Approximation order'); ylabel(ax, 'RMS ripple error [% of switching ripple]');
    title(ax, 'Ripple (y - y_{dc})');
    legend(ax, 'Location', 'southoutside', 'NumColumns', 2);

    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    yyaxis(ax, 'left');
    plot(ax, metrics.order, 1e3*metrics.dc_err_Vout, 's-', 'LineWidth', 1.5, 'DisplayName', 'V_{out} whole run');
    plot(ax, metrics.order, 1e3*metrics.dc_init_err_Vout, 's:', 'LineWidth', 1.5, 'DisplayName', 'V_{out} initial');
    plot(ax, metrics.order, 1e3*metrics.dc_step_err_Vout, 's--', 'LineWidth', 1.5, 'DisplayName', 'V_{out} after step');
    ylabel(ax, 'RMS error V_{out} [mV]');
    yyaxis(ax, 'right');
    plot(ax, metrics.order, 1e3*metrics.dc_err_IL, 'o-', 'LineWidth', 1.5, 'DisplayName', 'I_{L1} whole run');
    plot(ax, metrics.order, 1e3*metrics.dc_init_err_IL, 'o:', 'LineWidth', 1.5, 'DisplayName', 'I_{L1} initial');
    plot(ax, metrics.order, 1e3*metrics.dc_step_err_IL, 'o--', 'LineWidth', 1.5, 'DisplayName', 'I_{L1} after step');
    ylabel(ax, 'RMS error I_{L1} [mA]');
    xticks(ax, unique(metrics.order)); xlabel(ax, 'Approximation order');
    title(ax, 'DC component (averaged model)');
    legend(ax, 'Location', 'southoutside', 'NumColumns', 2);
end
