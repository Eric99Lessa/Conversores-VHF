function h = plot_signals(ax, S, options)
%PLOT_SIGNALS Draw signals on one axes with the project's line styles and colours.
%   h = PLOT_SIGNALS(ax, S) draws each row of the cell array S = {x, y, name, key, style, err}
%   (key, style and err optional) and returns the line handles. y may have several columns (one line
%   each; name then a string array, one per column). key sets the colour and width:
%     "ref"         black, thick: the reference (Simscape, a measured or exact curve)
%     a plant name  that plant's fixed colour (plant_color: its position in plant_names), so a
%                   plant looks the same in every figure; variants of one plant: same key, other style
%     "black"       black, thin: a set point, a designed response, the mean of a ripple
%     "gray"        light gray, thin: what lies behind the result (a waveform's ripple)
%     a number k    the k-th default colour: variants of one series (same k, other style), or the
%                   same series in several axes; it does not advance the turn
%     "" / absent   MATLAB's default colour order, in turn over the lines drawn on these axes
%   style: line style and marker ("-", "--", ":", "o-", "o", ...), default "-"; "stairs", "stairs--",
%   ...: each value held until the next (controller signals); "mark": a large circle around a point.
%   err: error bars of +- err (the size of y). Names and labels are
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
    GRAY = [0.75 0.75 0.75];
    hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
    ax.FontSize = 10;
    co = ax.ColorOrder;
    n_turn = getappdata(ax, 'plot_signals_turn');  % lines in turn drawn so far
    if isempty(n_turn), n_turn = 0; end

    h = gobjects(0);
    for i = 1:size(S, 1)
        row = [S(i, :), repmat({""}, 1, 6 - size(S, 2))];
        [x, y, name, key, style, err] = row{:};
        held = startsWith(style, "stairs");
        style = erase(style, "stairs");
        if style == "", style = "-"; end
        msize = 6;  w_mark = [];
        if style == "mark", style = "o";  msize = 12;  w_mark = 2; end
        name = string(name);
        for j = 1:size(y, 2)
            if isnumeric(key)
                c = co(mod(key - 1, size(co, 1)) + 1, :);  w = W_LINE;
            elseif key == "ref"
                c = [0 0 0];  w = W_REF;
            elseif key == "black"
                c = [0 0 0];  w = W_LINE;
            elseif key == "gray"
                c = GRAY;  w = W_LINE;
            elseif key ~= ""
                c = plant_color(key, co);  w = W_LINE;
            else
                c = co(mod(n_turn, size(co, 1)) + 1, :);  w = W_LINE;  n_turn = n_turn + 1;
            end
            nm = regexprep(name(min(j, numel(name))), '(?<!\\)_(?!\{)', '\\_');   % TeX: a bare _ (GSSAM_expint) stays a _
            if ~isempty(w_mark), w = w_mark; end
            look = {style, 'Color', c, 'LineWidth', w, 'MarkerSize', msize, 'DisplayName', nm};
            if isnumeric(err)
                h(end + 1) = errorbar(ax, x, y(:, j), err(:, j), look{:}); %#ok<AGROW>
            elseif held
                h(end + 1) = stairs(ax, x, y(:, j), look{:}); %#ok<AGROW>
            else
                h(end + 1) = plot(ax, x, y(:, j), look{:}); %#ok<AGROW>
            end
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
        error("plot_signals:key", "Colour key ""%s"" is not ""ref"", ""black"", ""gray"", a number or a plant of plant_names().", key);
    end
    c = co(mod(k - 1, size(co, 1)) + 1, :);
end
