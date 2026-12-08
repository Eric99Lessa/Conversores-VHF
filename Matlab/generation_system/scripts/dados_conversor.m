%% Gerador
K_e = 5.4e-3; % [V/rpm] PHASE RMS EMF per rpm (line-line: sqrt(3)*K_e; test report, Documentação/Gerador Thema)
p = 5; % Numero de pares de pólos
R_ger = 1.94; % [mOhm] per phase, cold (test report)
L_ger = 77; % [uH] per phase, +/- 13 uH (test report)
f_min = 1800*p/60;
f_max = 8400*p/60;

%% Retificador trifásico
V_fwd = 1.46/2; % em Volts e I_fwd = 150A
R_on = (1.46-1.13)/(150 - 50); % Ohm - on resistance
G_off = 100e-6/1200; % S - off conductance: I_R = 100 uA at V_R = 1200 V (VUO110-12NO7 datasheet, Documentação/Rectifier); the Simscape block reads S

%% Capacitores
C_in = 12; % mF - Conferir unidade no simulink
C_in_esr = 29; % mOhm
C_out = 12; % mF - Conferir unidade no simulink
C_out_esr = 29; % mOhm

%% Indutores
L = 80; % mH - Conferir unidade no simulink
R_L = 100; % mOhm - Conferir unidade no simulink

%% PWM frequency
f_pwm = 10e3;
T_pwm = 1/f_pwm;