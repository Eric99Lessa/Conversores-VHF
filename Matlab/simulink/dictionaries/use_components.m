function use_components(p)
%USE_COMPONENTS Point simulink/dictionaries/components.sldd at the components of p.
%   USE_COMPONENTS(p) makes components.sldd (the dictionary every switching model
%   is linked to) reference exactly the dictionaries listed in p.components
%   (p.components.<type>.dictionary, set by gssam_params), so the blocks read
%   the same component values as the GSSAM. Call it before simulating.

    names = string(cellfun(@(f) p.components.(f).dictionary, fieldnames(p.components), 'Uni', 0));
    want = names + ".sldd";

    dd = Simulink.data.dictionary.open("components.sldd");
    have = string(dd.DataSources);
    if isequal(sort(have(:)), sort(want(:)))
        return
    end
    for s = setdiff(have(:).', want(:).')
        removeDataSource(dd, s);
    end
    for s = setdiff(want(:).', have(:).')
        addDataSource(dd, s);
    end
    saveChanges(dd);
    fprintf("  Components: %s\n", strjoin(names, ", "));
end
