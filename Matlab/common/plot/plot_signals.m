function h = plot_signals(ax, S, options)
%PLOT_SIGNALS Draw signals on one axes with the project's line styles and colours.
%   h = PLOT_SIGNALS(ax, S) draws each row of the cell array S = {x, y, name, key, style}
%   (key and style optional) and returns the line handles. y may have several columns (one line
%   each; name then a string array, one per column). key sets the colour and width:
%     "ref"         black, thick: the reference (Simscape, a measured or exact curve)
%     a plant name  that plant's fixed colour (plant_color: its position in plant_names), so a
%                   plant looks the same in every figure; variants of one plant: same key, other style
%     "" / absent   MATLAB's default colour order, in turn over the lines drawn on these axes
%   style: line style and marker ("-", "--", ":", "o-", "o", ...), default "-". Names and labels are
%   TeX (i_{L1}); a bare underscore in a name (GSSAM_expint) is kept as an underscore.
%   Options: XLabel, YLabel, Title, XLim, YLim, XScale / YScale ("linear" | "log"),
%   Legend ("best", a location, a tile name of the layout, "none"; default "best"), LegendColumns.
%   x may be categorical (e.g. plant names). Call it again on the same axes to add lines.
%   Line widths, colours and fonts are set here only (user, 2026-12-14); new_figure and
%   save_figure set the rest.

    arguments
        ax (1,1) matlab.graphics.axis.Axes
        S cell
        options.XLabel (1,1) string = ""
        options.YLabel (1,1) string = ""
        options.Title (1,1) string = ""
        options.XLim double = []
        options.YLim double = []
        options.XScale (1,1) string = "linear"
        options.YScale (1,1) string = "linear"
        options.Legend (1,1) string = "best"
        options.LegendColumns (1,1) double = 1
    end
    W_REF = 2.6;  W_LINE = 1.2;                    % reference and model line widths
    hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
    ax.FontSize = 10;
    co = ax.ColorOrder;
    n_turn = getappdata(ax, 'plot_signals_turn');  % lines in turn drawn so far
    if isempty(n_turn), n_turn = 0; end

    h = gobjects(0);
    for i = 1:size(S, 1)
        row = [S(i, :), repmat({""}, 1, 5 - size(S, 2))];
        [x, y, name, key, style] = row{:};
        if style == "", style = "-"; end
        name = string(name);
        for j = 1:size(y, 2)
            if key == "ref"
                c = [0 0 0];  w = W_REF;
            elseif key ~= ""
                c = plant_color(key, co);  w = W_LINE;
            else
                c = co(mod(n_turn, size(co, 1)) + 1, :);  w = W_LINE;  n_turn = n_turn + 1;
            end
            nm = regexprep(name(min(j, numel(name))), '(?<!\\)_(?!\{)', '\\_');   % TeX: a bare _ (GSSAM_expint) stays a _
            h(end + 1) = plot(ax, x, y(:, j), style, 'Color', c, 'LineWidth', w, 'MarkerSize', 6, ...
                              'DisplayName', nm); %#ok<AGROW>
            if nm == "", h(end).HandleVisibility = 'off'; end
        end
    end
    setappdata(ax, 'plot_signals_turn', n_turn);

    set(ax, 'XScale', options.XScale, 'YScale', options.YScale, 'TickLabelInterpreter', 'tex');
    if ~isempty(options.XLim), xlim(ax, options.XLim); end
    if ~isempty(options.YLim), ylim(ax, options.YLim); end
    if options.XLabel ~= "", xlabel(ax, options.XLabel); end
    if options.YLabel ~= "", ylabel(ax, options.YLabel); end
    if options.Title ~= "", title(ax, options.Title, 'FontWeight', 'normal'); end
    if options.Legend == "none" || ~any(arrayfun(@(l) l.HandleVisibility == "on", ax.Children))
        legend(ax, 'off');
    elseif ismember(options.Legend, ["north", "south", "east", "west"]) && isa(ax.Parent, 'matlab.graphics.layout.TiledChartLayout')
        lg = legend(ax, 'NumColumns', options.LegendColumns);
        lg.Layout.Tile = options.Legend;
    else
        legend(ax, 'Location', options.Legend, 'NumColumns', options.LegendColumns);
    end
end

function c = plant_color(key, co)
%PLANT_COLOR A plant's fixed colour: the default colour order at its position in plant_names after
%   Simscape (the reference, black). A key that is no plant: error (typo in a script).
    names = plant_names();
    k = find(names(2:end) == key, 1);
    if isempty(k)
        error("plot_signals:key", "Colour key ""%s"" is neither ""ref"" nor a plant of plant_names().", key);
    end
    c = co(mod(k - 1, size(co, 1)) + 1, :);
end
