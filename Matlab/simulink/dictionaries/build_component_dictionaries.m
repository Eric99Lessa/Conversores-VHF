function build_component_dictionaries(options)
%BUILD_COMPONENT_DICTIONARIES Create the Simulink data dictionaries of the components.
%   One dictionary per component (simulink/dictionaries/<name>.sldd). Each holds
%   one struct entry named after the component type, read by the blocks of the
%   switching models (e.g. the Inductor block: l = inductor.L, r = inductor.R):
%
%     inductor_80mH.sldd  inductor.L = 80 mH, inductor.R = 10 mOhm (series resistance)
%     inductor_80uH.sldd  inductor.L = 80 uH, inductor.R = 0.1 Ohm
%     capacitor.sldd      capacitor.C
%     diode.sldd          diode.Vf, diode.R_on
%     igbt.sldd           igbt.R_on
%     mosfet.sldd         mosfet.R_ds, .Vth, .G_off, .body_Vf, .body_R_on
%
%   plus components.sldd, the dictionary every switching model is linked to: it
%   only references one dictionary per component type, chosen by use_components(p)
%   before each simulation. Two dictionaries of the same type (inductor_80mH,
%   inductor_80uH) define the same entry, so only one of them is referenced at a time.
%
%   gssam_params reads the same dictionaries, so the GSSAM always uses the values of
%   the components the switching model simulates. To add a variant (another inductor,
%   ...) add a line to the table below and run this again.
%
%   BUILD_COMPONENT_DICTIONARIES(Force=true) overwrites existing dictionaries
%   (default: only missing ones are created).

    arguments
        options.Force (1,1) logical = false
    end

    % Units: L [H], R [Ohm] series resistance, C [F], Vf [V] forward voltage,
    % R_on / R_ds [Ohm] on-resistance, Vth [V] gate threshold, G_off [S] off conductance,
    % body_Vf [V] / body_R_on [Ohm] MOSFET body diode
    comps = {
        "inductor_80mH", "inductor",  struct('L', 80e-3, 'R', 10e-3)
        "inductor_80uH", "inductor",  struct('L', 80e-6, 'R', 0.1)
        "capacitor",     "capacitor", struct('C', 12e-3)
        "diode",         "diode",     struct('Vf', 0.8, 'R_on', 1e-4)
        "igbt",          "igbt",      struct('R_on', 1e-4)
        "mosfet",        "mosfet",    struct('R_ds', 1e-4, 'Vth', 6, 'G_off', 1e-9, ...
                                             'body_Vf', 0.8, 'body_R_on', 1e-4)
    };
    folder = fileparts(mfilename('fullpath'));
    Simulink.data.dictionary.closeAll('-discard');
    for k = 1:size(comps, 1)
        file = fullfile(folder, comps{k, 1} + ".sldd");
        if isfile(file)
            if ~options.Force
                continue
            end
            delete(file);
        end
        dd = Simulink.data.dictionary.create(file);
        sec = getSection(dd, 'Design Data');
        addEntry(sec, comps{k, 2}, comps{k, 3});
        saveChanges(dd);
        close(dd);
        fprintf("Created %s\n", file);
    end

    % Top dictionary linked to the models (references set by use_components)
    file = fullfile(folder, "components.sldd");
    if ~isfile(file) || options.Force
        if isfile(file), delete(file); end
        dd = Simulink.data.dictionary.create(file);
        dd.EnableAccessToBaseWorkspace = true;   % the models also read p, IL0, ... from the workspace
        for name = ["inductor_80mH", "capacitor", "diode", "igbt"]
            addDataSource(dd, name + ".sldd");
        end
        saveChanges(dd);
        close(dd);
        fprintf("Created %s\n", file);
    end
end
