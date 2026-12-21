function mdl = build_balance_model(mdl)
%BUILD_BALANCE_MODEL  'denge_robotu.slx' Simulink modelini programatik olarak kurar.
%
%   build_balance_model            % denge_robotu.slx olusturur ve acar
%
%   Yapisi:
%     Clock ------------------------------------------+
%                                                     v
%     [Unit Delay] --u--> [Robot dinamigi (plant_dyn)] --zdot--> [Integrator] --z-->
%          ^                                                                     |
%          |                       [ZOH Ts] <------------------------------------+
%          |                          |
%     [Denetleyici (controller_step)] <-- Digital Clock (Ts)
%          |-- dbg  --> To Workspace (log_c)
%          |-- stop --> Stop Simulation
%     z    --> To Workspace (log_z), plant aux --> To Workspace (log_p)
%     Kapsamlar: egim [deg], motor gerilimleri [V]
%
%   Gerekenler: yalniz Simulink. Parametreler calisma alanindan okunur:
%   PL, CT, REF, Z0, Ts, Tlog  (run_scenario bunlari hazirlar).

if nargin < 1, mdl = 'denge_robotu'; end
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl);
open_system(mdl);

set_param(mdl, 'Solver', 'ode4', 'FixedStep', '5e-4', 'StopTime', '10', ...
    'SaveOutput', 'off', 'SaveTime', 'off', 'SaveState', 'off', ...
    'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off');

% ---------------------------------------------------------------- bloklar
add_block('simulink/Sources/Clock',            [mdl '/Saat'],          'Position', [ 40  40  70  70]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Robot dinamigi'], 'Position', [260  60 420 160]);
add_block('simulink/Continuous/Integrator',     [mdl '/Integrator'],   'Position', [480  80 520 120], 'InitialCondition', 'Z0');
add_block('simulink/Discrete/Zero-Order Hold',  [mdl '/Ornekleme'],    'Position', [480 230 520 270], 'SampleTime', 'Ts');
add_block('simulink/Sources/Digital Clock',     [mdl '/Dijital saat'], 'Position', [480 300 520 330], 'SampleTime', 'Ts');
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Denetleyici (ESP32)'], 'Position', [260 220 420 330]);
add_block('simulink/Discrete/Unit Delay',       [mdl '/Hesap gecikmesi'], 'Position', [150 90 190 130], ...
    'InitialCondition', '[0;0]', 'SampleTime', 'Ts');
add_block('simulink/Sinks/To Workspace', [mdl '/log_z'], 'Position', [640  60 720  90], ...
    'VariableName', 'log_z', 'SaveFormat', 'Structure With Time', 'SampleTime', 'Tlog');
add_block('simulink/Sinks/To Workspace', [mdl '/log_p'], 'Position', [480 160 560 190], ...
    'VariableName', 'log_p', 'SaveFormat', 'Structure With Time', 'SampleTime', 'Tlog');
add_block('simulink/Sinks/To Workspace', [mdl '/log_c'], 'Position', [100 360 180 390], ...
    'VariableName', 'log_c', 'SaveFormat', 'Structure With Time', 'SampleTime', 'Ts');
add_block('simulink/Sinks/Stop Simulation', [mdl '/Dustu'], 'Position', [100 410 130 440]);
add_block('simulink/Math Operations/Gain', [mdl '/theta [deg]'], 'Position', [660 120 720 150], ...
    'Gain', '[0 0 180/pi 0 0 0 0 0]', 'Multiplication', 'Matrix(K*u)');
add_block('simulink/Sinks/Scope', [mdl '/Egim [deg]'],    'Position', [770 115 800 155]);
add_block('simulink/Sinks/Scope', [mdl '/Gerilim [V]'],   'Position', [100 300 130 340]);

% ---------------------------------------------------------------- MATLAB Function kodlari
set_mlfcn([mdl '/Robot dinamigi'], sprintf([ ...
    'function [zdot, aux] = fcn(z, u, t, PL)\n' ...
    '%% Robotun dogrusal olmayan dinamigi: plant_dyn.m\n' ...
    '[zdot, aux] = plant_dyn(z, u, t, PL);\n']), {'PL'});
set_mlfcn([mdl '/Denetleyici (ESP32)'], sprintf([ ...
    'function [u, dbg, stop] = fcn(zm, t, CT, REF)\n' ...
    '%% 200 Hz ayrik denetleyici: controller_step.m\n' ...
    '[u, dbg, stop] = controller_step(zm, t, CT, REF);\n']), {'CT', 'REF'});

% ---------------------------------------------------------------- baglantilar
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
L('Integrator/1',          'Robot dinamigi/1');
L('Hesap gecikmesi/1',     'Robot dinamigi/2');
L('Saat/1',                'Robot dinamigi/3');
L('Robot dinamigi/1',      'Integrator/1');
L('Robot dinamigi/2',      'log_p/1');
L('Integrator/1',          'Ornekleme/1');
L('Integrator/1',          'log_z/1');
L('Integrator/1',          'theta [deg]/1');
L('theta [deg]/1',         'Egim [deg]/1');
L('Ornekleme/1',           'Denetleyici (ESP32)/1');
L('Dijital saat/1',        'Denetleyici (ESP32)/2');
L('Denetleyici (ESP32)/1', 'Hesap gecikmesi/1');
L('Denetleyici (ESP32)/1', 'Gerilim [V]/1');
L('Denetleyici (ESP32)/2', 'log_c/1');
L('Denetleyici (ESP32)/3', 'Dustu/1');

set_param(mdl, 'Description', ['Denge robotu simulasyonu. Senaryo: run_scenario(''ileri_1m''). ' ...
    'Butun testler: run_all_tests. Parametreler: robot_params.m, design_controller.m']);
save_system(mdl);
fprintf('Model kuruldu: %s.slx\n', mdl);
end

function set_mlfcn(blk, code, params)
% MATLAB Function bloguna kod yazar, verilen girisleri 'Parameter' yapar
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
if isempty(ch)
    error('MATLAB Function blogu bulunamadi: %s', blk);
end
ch.Script = code;
for i = 1:numel(params)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', params{i});
    d.Scope = 'Parameter';
end
end
