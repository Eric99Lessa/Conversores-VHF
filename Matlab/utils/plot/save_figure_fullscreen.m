function save_figure_fullscreen(fig, file, options)
%SAVE_FIGURE_FULLSCREEN Resize a figure to the full screen, then save it.
%   SAVE_FIGURE_FULLSCREEN(fig, file) sets the figure to the size of the
%   screen and exports it with exportgraphics, so the saved image has the
%   layout of a full-screen window instead of the small default figure.
%   SAVE_FIGURE_FULLSCREEN(..., Resolution=150) sets the image resolution (dpi).
%
%   The size is set through Position, not WindowState = 'maximized':
%   maximizing waits for the window manager and can hang MATLAB sessions
%   started by other programs (e.g. the MATLAB MCP server).

    arguments
        fig (1,1) matlab.ui.Figure
        file (1,1) string
        options.Resolution (1,1) double {mustBePositive} = 150
    end

    screen = get(groot, 'ScreenSize');      % [left bottom width height] in pixels
    fig.Units = 'pixels';
    fig.Position = [1, 1, screen(3), screen(4)];
    drawnow;
    exportgraphics(fig, file, 'Resolution', options.Resolution);
end
