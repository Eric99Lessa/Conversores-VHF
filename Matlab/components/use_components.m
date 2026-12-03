function use_components(p)
%USE_COMPONENTS Point components/components.sldd at the components of p.
%   USE_COMPONENTS(p) makes components.sldd (the dictionary every switching model
%   is linked to) reference exactly the dictionaries listed in p.components
%   (p.components.<type>.dictionary, set by converter_params) plus generator, rectifier and variac
%   (the side circuits' components, one variant each), so the blocks read
%   the same component values as the GSSAM. Call it before simulating.

    names = string(cellfun(@(f) p.components.(f).dictionary, fieldnames(p.components), 'Uni', 0));
    always = ["generator", "rectifier", "variac"];   % one variant each: always referenced (side circuits)
    names = unique([names(:); always(:)], 'stable');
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
