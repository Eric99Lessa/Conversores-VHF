function [fig_total, fig_parts] = plot_gssam_timing(metrics)
%PLOT_GSSAM_TIMING Wall time of each GSSAM run, with the switching model as text.
%   [fig_total, fig_parts] = PLOT_GSSAM_TIMING(metrics) creates
%     fig_total  one bar per GSSAM order with its total time (sim()); each
%                label also shows how many times faster than the switching run
%     fig_parts  one bar chart per part of the time:
%                Execution, Compile, Others (sim() overhead)
%   The switching (Simscape) run is much slower, so it is not drawn (it would
%   squash the GSSAM bars): its times are written in the titles instead.
%   Uses the time columns of compare_gssam and metrics.Properties.UserData
%   (switching_time, and switching_init / switching_exec when recorded).

    ud = metrics.Properties.UserData;
    sw_init = NaN; sw_exec = NaN;
    if isfield(ud, 'switching_init'), sw_init = ud.switching_init; end
    if isfield(ud, 'switching_exec'), sw_exec = ud.switching_exec; end
    sw_other = max(ud.switching_time - sw_init - sw_exec, 0);   % NaN without the breakdown

    labels = "Order " + string(metrics.order);
    other = max(metrics.sim_time - metrics.init_time - metrics.exec_time, 0);

    %% Total time
    fig_total = figure('Name', 'GSSAM - total time');
    ax = axes(fig_total);
    time_bars(ax, labels, metrics.sim_time, ud.switching_time);
    ylabel(ax, 'Wall time [s]');
    title(ax, 'Total time of one run (compile + execution + overhead, same simulated time for all)');
    subtitle(ax, sprintf('Switching model: %s', sw_text(ud.switching_time)));

    %% Parts of the time
    fig_parts = figure('Name', 'GSSAM - time by part');
    tl = tiledlayout(fig_parts, 1, 3, 'TileSpacing', 'compact');
    title(tl, 'Time of one run, by part');
    parts = {'Execution', metrics.exec_time, sw_exec; ...
             'Compile',   metrics.init_time, sw_init; ...
             'Others',    other,             sw_other};
    for i = 1:size(parts, 1)
        ax = nexttile(tl);
        time_bars(ax, labels, parts{i, 2}, parts{i, 3});
        title(ax, parts{i, 1});
        subtitle(ax, "Switching model: " + sw_text(parts{i, 3}));
        ylabel(ax, 'Wall time [s]');
    end
end

function time_bars(ax, labels, values, sw_value)
%TIME_BARS One bar per GSSAM run, labelled with its time and the speed-up
%   relative to the switching model (sw_value; omitted when NaN).
    hold(ax, 'on'); grid(ax, 'on');
    bar(ax, categorical(labels, labels), values, 'FaceColor', [0 0.447 0.741]);
    txt = compose("%.1f s", values);
    if ~isnan(sw_value)
        txt = txt + compose("\n(%.0f× faster)", sw_value./values);
    end
    text(ax, 1:numel(values), values, txt, ...
         'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 9);
    ylim(ax, [0, 1.2*max([values; eps])]);
    xtickangle(ax, 30);
end

function s = sw_text(value)
    if isnan(value)
        s = "not recorded";
    else
        s = sprintf("%.1f s", value);
    end
end
