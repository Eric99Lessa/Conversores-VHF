# Converter control – closed-loop simulation

`script_converter_control.m` sets the test (converter, control law, loads), runs
`../simulink/boost_control.slx` and saves `data/boost_data.mat`, used by `../observers/`.
`controller/` holds the MATLAB Function code of the controller blocks.
