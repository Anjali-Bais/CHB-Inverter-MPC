function build_chb_mpc_circuit()
% BUILD_CHB_MPC_CIRCUIT  Builds, saves and runs the Part B Simulink model:
% 5-level CHB inverter drawn as a real circuit (2 DC sources, 8 switches,
% RL load) with Simscape blocks, controlled by the MPC in chb_mpc.m.
%
% How to use:
%   1. Put this file and chb_mpc.m in the same folder.
%   2. Make that folder MATLAB's current folder.
%   3. Type  build_chb_mpc_circuit  in the Command Window (without .m).
% It creates chb_mpc_circuit.slx, runs it for 0.2 s and prints the THD.
% Needs Simscape (the Foundation Library); powergui is NOT used.
%
% Each H-bridge: S1 = leg A upper, S2 = leg A lower,
%                S3 = leg B upper, S4 = leg B lower.
% Bridge 1 node B is joined to bridge 2 node A (series connection), and
% the load runs from bridge 1 node A to bridge 2 node B.

mdl = 'chb_mpc_circuit';
Ts  = '20e-6';
dt  = 2e-6;

if ~isfile('chb_mpc.m')
    error('chb_mpc.m not found. Put it in the current folder: %s', pwd);
end
code = fileread('chb_mpc.m');

if bdIsLoaded(mdl), close_system(mdl, 0); end
if isfile([mdl '.slx']), delete([mdl '.slx']); end
new_system(mdl);
open_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
    'FixedStep', num2str(dt), 'StopTime', '0.2', ...
    'ReturnWorkspaceOutputs', 'on', 'ReturnWorkspaceOutputsName', 'out');

B  = @(name) [mdl '/' name];
pl = @(h1, h2) add_line(mdl, h1, h2, 'autorouting', 'on');
ln = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');

%% ---------------- Controller (same as Part A) ----------------
add_block('simulink/User-Defined Functions/MATLAB Function', B('MPC'), ...
    'Position', [260 40 400 430]);
set_mpc_code(B('MPC'), code, Ts);
add_block('simulink/Discrete/Zero-Order Hold', B('ZOH_i'), ...
    'Position', [140 50 180 80], 'SampleTime', Ts);
add_block('simulink/Sources/Digital Clock', B('DigitalClock'), ...
    'Position', [130 95 190 125], 'SampleTime', Ts);
cname = {'Ipk', 'f', 'Vdc', 'R', 'L', 'Ts', 'lambda'};
cval  = {'8', '50', '100', '10', '0.02', Ts, '0.02'};
for k = 1:numel(cname)
    y = 140 + (k-1)*40;
    add_block('simulink/Sources/Constant', B(cname{k}), ...
        'Position', [130 y 190 y+25], 'Value', cval{k});
end
ln('ZOH_i/1', 'MPC/1');
ln('DigitalClock/1', 'MPC/2');
for k = 1:numel(cname)
    ln([cname{k} '/1'], sprintf('MPC/%d', k+2));
end

% Gate signals: one-sample delay, start in the zero state, split into 8
add_block('simulink/Discrete/Unit Delay', B('UD_gates'), ...
    'Position', [450 60 490 100], 'SampleTime', Ts, ...
    'InitialCondition', '[0 1 0 1 0 1 0 1]');
add_block('simulink/Signal Routing/Demux', B('Demux_g'), ...
    'Position', [530 20 535 420], 'Outputs', '8');
ln('MPC/1', 'UD_gates/1');
ln('UD_gates/1', 'Demux_g/1');

add_block('simulink/Sinks/Scope', B('Scope_vcmd'), 'Position', [450 200 480 230]);
ln('MPC/2', 'Scope_vcmd/1');
add_block('simulink/Sinks/To Workspace', B('TW_nchg'), ...
    'Position', [450 380 530 410], 'VariableName', 'nchg', ...
    'SaveFormat', 'Array', 'SampleTime', Ts);
ln('MPC/3', 'TW_nchg/1');

%% ---------------- Power circuit ----------------
nodeA = zeros(1, 2);  nodeB = zeros(1, 2);  vneg = zeros(1, 2);
for b = 1:2
    x0 = 620 + (b-1)*520;
    src = sprintf('Vdc%d', b);
    add_block('fl_lib/Electrical/Electrical Sources/DC Voltage Source', B(src), ...
        'Position', [x0 200 x0+40 260]);
    set_any(B(src), {'v0', 'V0', 'v'}, '100');
    hv = get_param(B(src), 'PortHandles');
    vpos = hv.LConn(1);  vneg(b) = hv.RConn(1);

    e1 = zeros(1, 4);  e2 = zeros(1, 4);
    for s = 1:4
        sw  = sprintf('S%d_B%d', s, b);
        cvt = sprintf('G%d_B%d', s, b);
        col = mod(s-1, 2);  row = floor((s-1)/2);        % S1,S2 left; S3,S4 right
        xs = x0 + 120 + 200*row;  ys = 60 + 220*col;
        add_block('nesl_utility/Simulink-PS Converter', B(cvt), ...
            'Position', [xs-70 ys+5 xs-40 ys+35]);
        try, set_param(B(cvt), 'FilteringAndDerivatives', 'zero'); catch, end
        add_block('fl_lib/Electrical/Electrical Elements/Switch', B(sw), ...
            'Position', [xs ys xs+50 ys+50], 'Orientation', 'down');
        hc = get_param(B(cvt), 'PortHandles');
        [~, e] = split_ports(mdl, sw, hc.RConn(1), {'L1', 'L2', 'R1', 'R2'});
        e1(s) = e(1);  e2(s) = e(2);
        add_line(mdl, sprintf('Demux_g/%d', 4*(b-1) + s), [cvt '/1'], ...
            'autorouting', 'on');
    end
    % H-bridge: S1, S3 tops to +; S2, S4 bottoms to -; nodes A and B between
    pl(e1(1), vpos);   pl(e1(3), vpos);
    pl(e2(1), e1(2));  pl(e2(3), e1(4));
    pl(e2(2), vneg(b)); pl(e2(4), vneg(b));
    nodeA(b) = e2(1);  nodeB(b) = e2(3);
end
pl(nodeB(1), nodeA(2));                 % bridges in series

% Load: node A1 -> current sensor -> R -> L -> node B2
add_block('fl_lib/Electrical/Electrical Sensors/Current Sensor', B('CurrentSensor'), ...
    'Position', [800 520 850 570]);
add_block('fl_lib/Electrical/Electrical Elements/Resistor', B('R_load'), ...
    'Position', [920 525 980 565]);
set_any(B('R_load'), {'R', 'r'}, '10');
add_block('fl_lib/Electrical/Electrical Elements/Inductor', B('L_load'), ...
    'Position', [1040 525 1100 565]);
set_any(B('L_load'), {'l', 'L'}, '0.02');
add_block('nesl_utility/PS-Simulink Converter', B('PS_i'), ...
    'Position', [800 620 830 650]);
try, set_param(B('PS_i'), 'Unit', 'A'); catch, end
hpi = get_param(B('PS_i'), 'PortHandles');
[~, ce] = split_ports(mdl, 'CurrentSensor', hpi.LConn(1), {'R1', 'R2', 'L1', 'L2'});
hr = get_param(B('R_load'), 'PortHandles');
hl = get_param(B('L_load'), 'PortHandles');
pl(nodeA(1), ce(1));  pl(ce(2), hr.LConn(1));
pl(hr.RConn(1), hl.LConn(1));  pl(hl.RConn(1), nodeB(2));

% Inverter output voltage: node A1 to node B2
add_block('fl_lib/Electrical/Electrical Sensors/Voltage Sensor', B('VoltageSensor'), ...
    'Position', [1180 520 1230 570]);
add_block('nesl_utility/PS-Simulink Converter', B('PS_v'), ...
    'Position', [1180 620 1210 650]);
try, set_param(B('PS_v'), 'Unit', 'V'); catch, end
hpv = get_param(B('PS_v'), 'PortHandles');
[~, ve] = split_ports(mdl, 'VoltageSensor', hpv.LConn(1), {'R1', 'R2', 'L1', 'L2'});
pl(ve(1), nodeA(1));  pl(ve(2), nodeB(2));

% Ground and solver
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', B('Ground'), ...
    'Position', [640 320 670 350]);
add_block('nesl_utility/Solver Configuration', B('Solver'), ...
    'Position', [560 320 600 350]);
try
    set_param(B('Solver'), 'UseLocalSolver', 'on', ...
        'LocalSolverChoice', 'NE_BACKWARD_EULER_ADVANCER', ...
        'LocalSolverSampleTime', num2str(dt));
catch
    warning(['Could not set the local solver automatically. Open the ' ...
        'Solver Configuration block, tick "Use local solver", choose ' ...
        'Backward Euler and set the sample time to 2e-6.']);
end
hg = get_param(B('Ground'), 'PortHandles');
hs = get_param(B('Solver'), 'PortHandles');
pl(hg.LConn(1), vneg(1));
pl(hs.RConn(1), vneg(1));

%% ---------------- Measurements to Simulink ----------------
add_block('simulink/Math Operations/Gain', B('Isign'), ...
    'Position', [870 620 900 650], 'Gain', '1');
ln('PS_i/1', 'Isign/1');
ln('Isign/1', 'ZOH_i/1');
add_block('simulink/Sources/Sine Wave', B('Iref'), ...
    'Position', [870 690 910 730], 'Amplitude', '8', 'Frequency', '2*pi*50');
add_block('simulink/Signal Routing/Mux', B('Mux'), ...
    'Position', [960 640 965 720], 'Inputs', '2');
add_block('simulink/Sinks/Scope', B('Scope_i'), 'Position', [1000 665 1030 695]);
ln('Isign/1', 'Mux/1');  ln('Iref/1', 'Mux/2');  ln('Mux/1', 'Scope_i/1');
add_block('simulink/Sinks/To Workspace', B('TW_i'), ...
    'Position', [960 760 1040 790], 'VariableName', 'i', ...
    'SaveFormat', 'Array', 'SampleTime', num2str(dt));
ln('Isign/1', 'TW_i/1');
add_block('simulink/Sinks/Scope', B('Scope_v'), 'Position', [1260 600 1290 630]);
add_block('simulink/Sinks/To Workspace', B('TW_v'), ...
    'Position', [1260 660 1340 690], 'VariableName', 'v', ...
    'SaveFormat', 'Array', 'SampleTime', num2str(dt));
ln('PS_v/1', 'Scope_v/1');  ln('PS_v/1', 'TW_v/1');

save_system(mdl);
fprintf('Model %s.slx built and saved in %s\n', mdl, pwd);

%% ---------------- Run, check current direction, report ----------------
fprintf('Running the simulation (0.2 s), this can take a minute...\n');
try
    out = sim(mdl);
catch ME
    fprintf(2, '\nSimulation stopped with this error:\n%s\n', ME.message);
    fprintf(2, 'The model is saved; send a screenshot of this message.\n');
    return
end
N = round(0.1/dt);
if track_err(out, N, dt) > 1
    % Current sensor is the other way round: flip the sign and run again
    set_param(B('Isign'), 'Gain', '-1');
    save_system(mdl);
    fprintf('Current sensor direction corrected, running again...\n');
    out = sim(mdl);
end
h = 2:50;
X = abs(fft(out.v(end-N+1:end)))/N*2;
VTHD = sqrt(sum(X(5*h+1).^2))/X(6)*100;  V1 = X(6);
X = abs(fft(out.i(end-N+1:end)))/N*2;
ITHD = sqrt(sum(X(5*h+1).^2))/X(6)*100;  I1 = X(6);
fprintf('\nFundamental voltage : %.1f V peak\n', V1);
fprintf('Fundamental current : %.2f A peak (%.2f A rms)\n', I1, I1/sqrt(2));
fprintf('Voltage THD (to 50th): %.2f %%\n', VTHD);
fprintf('Current THD (to 50th): %.2f %%\n', ITHD);
fprintf('Changes per second   : %.0f per bridge\n', sum(out.nchg)/0.2/2);
fprintf('Tracking error       : %.3f A rms\n', track_err(out, N, dt));
assignin('base', 'out', out);
end

%% ================= Helpers =================
function e = track_err(out, N, dt)
i = out.i(:);
t = (0:numel(i)-1)'*dt;
k = numel(i)-N+1:numel(i);
e = sqrt(mean((i(k) - 8*sin(2*pi*50*t(k))).^2));
end

function [ps, e] = split_ports(mdl, blk, partner, pref)
% Finds the physical-signal port of a three-port Simscape block by
% connecting it to 'partner' (a converter port), and returns the two
% electrical ports in e (left-side port first).
ph = get_param([mdl '/' blk], 'PortHandles');
labels = {};  handles = [];
for k = 1:numel(ph.LConn)
    labels{end+1} = sprintf('L%d', k); handles(end+1) = ph.LConn(k); %#ok<AGROW>
end
for k = 1:numel(ph.RConn)
    labels{end+1} = sprintf('R%d', k); handles(end+1) = ph.RConn(k); %#ok<AGROW>
end
ps = [];  used = 0;
for q = 1:numel(pref)
    k = find(strcmp(labels, pref{q}), 1);
    if isempty(k), continue; end
    try
        add_line(mdl, handles(k), partner, 'autorouting', 'on');
        ps = handles(k);  used = k;
        break
    catch
    end
end
if isempty(ps)
    error('Could not find the signal port of block %s.', blk);
end
e = handles(setdiff(1:numel(handles), used, 'stable'));
end

function set_any(blk, names, val)
% Sets a block parameter, trying the possible parameter names in turn
for k = 1:numel(names)
    try
        set_param(blk, names{k}, val);
        return
    catch
    end
end
warning('Set the value of %s to %s by hand.', blk, val);
end

function set_mpc_code(blk, code, Ts)
try
    cfg = get_param(blk, 'MATLABFunctionConfiguration');
    cfg.FunctionScript = code;
    cfg.UpdateMethod   = 'Discrete';
    cfg.SampleTime     = Ts;
catch
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
    ch.Script      = code;
    ch.ChartUpdate = 'DISCRETE';
    ch.SampleTime  = Ts;
end
end
