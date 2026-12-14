function [f, tl] = new_figure(rows, cols, options)
%NEW_FIGURE Invisible figure with a compact tile layout: the start of every saved image.
%   [f, tl] = NEW_FIGURE(rows, cols) creates the figure (white, invisible: batch scripts never pop
%   windows) and its rows x cols tiledlayout; draw with plot_signals(nexttile(tl), ...) and save with
%   save_figure. Title= / Subtitle= the figure's title; Size= [width height] in pixels (default:
%   1100 wide, 300 per row + 60).
%   The sizes, fonts and line widths of every image are set here, in plot_signals and in
%   save_figure, nowhere else (user, 2026-12-14).

    arguments
        rows (1,1) double {mustBePositive, mustBeInteger} = 1
        cols (1,1) double {mustBePositive, mustBeInteger} = 1
        options.Title (1,1) string = ""
        options.Subtitle (1,1) string = ""
        options.Size (1,2) double = [1100, 300*rows + 60]
    end
    f = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [0 0 options.Size]);
    tl = tiledlayout(f, rows, cols, 'TileSpacing', 'compact', 'Padding', 'compact');
    if options.Title ~= ""
        title(tl, options.Title, 'FontSize', 12, 'FontWeight', 'bold');
    end
    if options.Subtitle ~= ""
        subtitle(tl, options.Subtitle, 'FontSize', 10);
    end
end
