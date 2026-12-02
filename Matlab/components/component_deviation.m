function dev = component_deviation(mode, options)
%COMPONENT_DEVIATION Per-phase deviations of the components of the switching models.
%   The switching model (simulink/interleaved_3ph_converter.slx) computes each value as
%   nominal * (1 + tol * deviation), e.g. the inductor of phase k:
%
%     l = inductor.L * (1 + inductor.tol.L * deviation.inductor.L(k))
%     r = inductor.R * (1 + inductor.tol.R * deviation.inductor.R(k))
%     c = capacitor.C * (1 + capacitor.tol.C * deviation.capacitor.C)
%
%   with inductor / capacitor the dictionary entries (nominal value + tolerance, see
%   build_component_dictionaries) and deviation the entry of components.sldd, in
%   [-1, 1] (fraction of the tolerance; 0 = nominal). A value with tol = 0 never changes.
%
%   dev = COMPONENT_DEVIATION("random") draws each deviation uniformly in [-1, 1]
%   (every phase on its own), stores it in components.sldd and prints the values it
%   gives for the components currently referenced.
%   COMPONENT_DEVIATION("random", Seed=s) makes the draw repeatable.
%   COMPONENT_DEVIATION("nominal") sets every deviation to 0.
%   COMPONENT_DEVIATION(..., Apply=false) only returns the struct.
%
%   The GSSAM always uses the nominal values; simulate_converter sets "nominal"
%   before each run so the GSSAM / switching comparisons stay valid. The dictionary is
%   saved only when the deviations change, so components.sldd stays unmodified in git.
%
%   Example (Monte Carlo on the switching model):
%       for s = 1:20
%           component_deviation("random", Seed=s);
%           out(s) = sim("interleaved_3ph_converter");
%       end
%       component_deviation("nominal");

    arguments
        mode (1,1) string {mustBeMember(mode, ["random", "nominal"])}
        options.Seed double = []
        options.Apply (1,1) logical = true
    end

    n_phases = 3;
    draw = @(n) zeros(1, n);
    if mode == "random"
        if isempty(options.Seed)
            stream = RandStream('mt19937ar', 'Seed', 'shuffle');
        else
            stream = RandStream('mt19937ar', 'Seed', options.Seed);
        end
        draw = @(n) 2*rand(stream, 1, n) - 1;
    end
    dev.inductor  = struct('L', draw(n_phases), 'R', draw(n_phases));
    dev.capacitor = struct('C', draw(1));

    if ~options.Apply
        return
    end
    dd = Simulink.data.dictionary.open("components.sldd");
    sec = getSection(dd, 'Design Data');
    if exist(sec, 'deviation')
        entry = getEntry(sec, 'deviation');
        if ~isequal(getValue(entry), dev)       % unchanged: no save (the file would change anyway)
            setValue(entry, dev);
            saveChanges(dd);
        end
    else
        addEntry(sec, 'deviation', dev);
        saveChanges(dd);
    end

    if mode == "random"
        ind = evalin(sec, 'inductor');
        cap = evalin(sec, 'capacitor');
        L = ind.L * (1 + ind.tol.L * dev.inductor.L);
        R = ind.R * (1 + ind.tol.R * dev.inductor.R);
        C = cap.C * (1 + cap.tol.C * dev.capacitor.C);
        fprintf("  Components drawn: L = [%s] uH, R = [%s] mOhm, C = %.4g mF\n", ...
                strjoin(compose("%.2f", L*1e6), " "), strjoin(compose("%.3f", R*1e3), " "), C*1e3);
    end
end
