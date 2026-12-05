function replot_gssam_study(study_dir, data)
%REPLOT_GSSAM_STUDY Redo the figures of a saved GSSAM study, without simulating.
%   REPLOT_GSSAM_STUDY(study_dir) loads <study_dir>/study.mat (saved by
%   run_gssam_study with save_raw = true), creates all figures with
%   plot_gssam_comparison and saves them full screen as <study_dir>/<figure>.png.
%   study_dir is absolute or relative to gssam/results/studies.
%   REPLOT_GSSAM_STUDY(stamp, data) uses data (fields gssam, sw, p, metrics)
%   already in memory instead of loading the file (avoids a second copy).
%   Each figure is closed right after it is saved, to limit memory use.
%   Example: replot_gssam_study("bidirectional_LV-resistor_HV-dc_iload_80uH_R1/20261202_194816")

    arguments
        study_dir (1,1) string
        data struct = struct()
    end
    if ~isfolder(study_dir)
        study_dir = fullfile(fileparts(fileparts(mfilename('fullpath'))), "results", "studies", study_dir);   % gssam/results
    end
    if isempty(fieldnames(data))
        fprintf("  loading %s...\n", fullfile(study_dir, "study.mat"));
        data = load(fullfile(study_dir, "study.mat"));
    end
    if ~isfield(data, 'gssam') || ~isfield(data, 'sw')
        error("replot_gssam_study:noRaw", "This study was saved without the simulated signals (save_raw = false).");
    end

    fprintf("  plotting...\n");
    figs = plot_gssam_comparison(data.gssam, data.sw, data.p, data.metrics);
    names = ["averaged", "waveform_V", "waveform_IL", "error_vs_order", "time_total", "time_by_part", "order_choice", "order_cost"];
    for i = 1:numel(figs)
        file = fullfile(study_dir, names(i) + ".png");
        fprintf("  saving %s\n", file);
        save_figure_fullscreen(figs(i), file);
        close(figs(i));
    end
end
