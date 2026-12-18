function save_figure(f, file, options)
%SAVE_FIGURE Save a figure of new_figure as a PNG, copy it to a page's image folder, close it.
%   SAVE_FIGURE(f, file) exports f at the project's resolution and closes it (one figure in memory
%   at a time). Copy= a folder (a page's docs/img), or a file there (another name), also gets it.

    arguments
        f (1,1) matlab.ui.Figure
        file (1,1) string
        options.Copy (1,1) string = ""
    end
    exportgraphics(f, file, 'Resolution', 120);
    if options.Copy ~= ""
        copyfile(file, options.Copy);
    end
    close(f);
end
