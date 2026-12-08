function build_test_profiles()
%BUILD_TEST_PROFILES Create common/test_profiles.sldd, the test commands read by duty_profiles.
%   Entries (Design Data):
%     duty_steps   open-loop duty staircase of the switched IGBT (duty_profiles(p, "dictionary")):
%                  .d0 [-] first duty (from t = 0; set p.d0 to it so the run starts in its steady
%                  state), .t [s] start of each change (row), .d [-] duty after each change (row),
%                  .t_ramp [s] duration of each change (a ramp; 0: a step)
%                  0.3 -> 0.7 -> 0.3 in changes of 0.1 (compare_filters): the first level held
%                  150 ms (an AC source settles from its no-load voltage), each change a ramp of
%                  t_ramp, then 50 ms at the level. A step of 0.1 on the 12 mF bus drove the
%                  current far negative (not physical: the GSSAM has no zero-current / DCM)
%   Overwrites the dictionary. Run again after changing the values here.

    file = fullfile(fileparts(mfilename('fullpath')), "test_profiles.sldd");
    levels = [0.3 0.4 0.5 0.6 0.7 0.6 0.5 0.4 0.3];
    t_first = 0.15;  t_ramp = 0.02;  t_hold = 0.05;          % [s]
    duty_steps = struct('d0', levels(1), 't', t_first + (t_ramp + t_hold)*(0:numel(levels) - 2), ...
                        'd', levels(2:end), 't_ramp', t_ramp);

    Simulink.data.dictionary.closeAll('test_profiles.sldd', '-discard');
    if isfile(file)
        delete(file);
    end
    dd = Simulink.data.dictionary.create(file);
    addEntry(getSection(dd, 'Design Data'), 'duty_steps', duty_steps);
    saveChanges(dd);
    close(dd);
end
