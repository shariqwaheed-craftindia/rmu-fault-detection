function build_simulink_models(p)
%BUILD_SIMULINK_MODELS  Programmatically creates the two Simulink models
%   (Simscape Electrical - Specialized Power Systems):
%
%     Radial_Distribution_11kV.slx   conventional radial feeder
%     RMU_Distribution_11kV.slx      RMU-based open-ring feeder
%
%   Model chain (Phase 1 - electrical ground truth):
%     66 kV Source -> V-I meas -> HV CB -> 66/11 kV T1 -> V-I meas -> 11 kV bus
%       -> feeder CB -> [RMU switch] -> V-I meas -> cable PI section -> [RMU switch]
%       -> node -> (RMU tee-off VCB) -> V-I meas -> 11/0.433 kV DT -> V-I meas -> 415 V load
%     + Three-Phase Fault block on the selected section.
%
%   Phase 2 - no protection: every breaker is driven by a fixed constant
%     (closed, RMU normally open point open). No relay, FPI or restoration.
%
%   Logged to workspace (out.<name>): Vbus Ibus Isec Vnode Inode Vlv Ilv fault(Fault_status)
%
%   Usage:  build_simulink_models            (uses rmu_params)
%           build_simulink_models(p)

if nargin < 1, p = rmu_params(); end
here = fileparts(mfilename('fullpath'));
build_model(p, 'radial', fullfile(here, [p.sim.mdlRadial '.slx']));
build_model(p, 'rmu',    fullfile(here, [p.sim.mdlRMU    '.slx']));
fprintf('Simulink models created in %s\n', here);
end

%% =========================================================================
function build_model(p, cfg, file)
[~, mdl] = fileparts(file);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(file, 'file'), delete(file); end
load_system('simulink');
load_sps_libs();
new_system(mdl);
open_system(mdl);

Ts = p.sim.Ts;  N = p.N;  w = 2*pi*p.f;
trySet(mdl, 'StopTime', num2str(p.sim.Tstop));
trySet(mdl, 'SolverType', 'Fixed-step');
trySet(mdl, 'Solver', 'FixedStepDiscrete');
trySet(mdl, 'FixedStep', num2str(Ts));
trySet(mdl, 'ReturnWorkspaceOutputs', 'on');

isRing = strcmp(cfg, 'rmu');
if isRing, ns = N+1; else, ns = N; end
from = (0:ns-1)';  to = (1:ns)';  if isRing, to(ns) = 0; end

%% ---- switching-device table ------------------------------------------
if isRing
    nsw = 2*N + 2;
    swName = cell(nsw,1);  swName{1} = 'CB_A';  swName{nsw} = 'CB_B';
    for k = 1:N
        swName{2*k}   = sprintf('RMU%d_L', k);     % ring switch toward lower node
        swName{2*k+1} = sprintf('RMU%d_R', k);     % ring switch toward higher node
    end
    swF = zeros(ns,1); swT = zeros(ns,1);
    swF(1) = 1;  for s = 2:ns, swF(s) = 2*(s-1) + 1; end
    for s = 1:N, swT(s) = 2*s; end;  swT(ns) = nsw;
    nopIdx  = swF(p.NOPsec);
    cmd0    = ones(nsw,1);  cmd0(nopIdx) = 0;
    paths   = {1:p.NOPsec-1, ns:-1:p.NOPsec};
    cbIdx   = [1 nsw];  headSec = [1 ns];
    rowY    = [100 900];
    ySrc    = 480;
else
    nsw = 1;  swName = {'CB_A'};
    swF = zeros(ns,1); swT = zeros(ns,1); swF(1) = 1;
    nopIdx = 0;  cmd0 = 1;  paths = {1:ns};
    cbIdx = 1;  headSec = 1;
    rowY = 100;  ySrc = 100;
end
nf = numel(paths);

%% ---- powergui -------------------------------------------------------------
pg = addb(mdl, 'powergui', 'powergui', pos(30, ySrc-90, 70, 40));
trySet(pg, 'SimulationMode', 'Discrete');
trySet(pg, 'SampleTime', num2str(Ts));
try
    isDisc = strcmpi(get_param(pg, 'SimulationMode'), 'Discrete');
catch
    isDisc = false;
end
if ~isDisc   % could not switch powergui to discrete -> continuous stiff solver
    warning('powergui could not be set to Discrete: using ode23tb, set powergui manually.');
    trySet(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode23tb', 'MaxStep', '1e-4');
end

%% ---- 66 kV source, T1, 11 kV bus ------------------------------------------
Zs = p.Vhv^2/p.src.Ssc;  Rs = Zs/sqrt(1+p.src.XR^2);  Ls = Rs*p.src.XR/w;
src = addb(mdl, 'Three-Phase Source', 'Grid_66kV', pos(30, ySrc, 60, 70));
trySet(src, 'Voltage', num2str(p.Vslack*p.Vhv), 'PhaseAngle', '0', ...
    'Frequency', num2str(p.f), 'InternalConnection', 'Yg', ...
    'Resistance', num2str(Rs,10), 'Inductance', num2str(Ls,10));

vi66 = addVI(mdl, 'VI_66kV', pos(140, ySrc, 50, 70));
cbhv = addBreaker(mdl, 'CB_HV_66kV', pos(240, ySrc, 50, 70), 'closed', false, p);
Zt = p.T1.Z;  Rt = Zt/sqrt(1+p.T1.XR^2);  Xt = Rt*p.T1.XR;
t1 = addb(mdl, 'Three-Phase Transformer (Two Windings)', 'T1_66_11kV_10MVA', pos(340, ySrc-5, 70, 80));
setXfmr(t1, p.T1.S, p.f, p.Vhv, p.Vmv, Rt, Xt);
vi11 = addVI(mdl, 'VI_11kV_Bus', pos(470, ySrc, 50, 70));

pconn(mdl, src, 'R', vi66, 'L');
pconn(mdl, vi66, 'R', cbhv, 'L');
pconn(mdl, cbhv, 'R', t1, 'L');
pconn(mdl, t1, 'R', vi11, 'L');

%% ---- feeder sections, switches, nodes -----------------------------------
anchor = cell(N+1,1);  anchor{1} = vi11;         % node 0 = 11 kV bus
swBlk  = cell(nsw,1);  measBlk = cell(ns,1);
nodeVI = cell(N,1);    lvVI = cell(N,1);
faultBlk = '';
W = 620;  x0 = 620;
for f = 1:nf
    y = rowY(f);  x = x0;
    for s = paths{f}
        if f == 1, sup = from(s); lod = to(s); swS = swF(s); swL = swT(s);
        else,      sup = to(s);   lod = from(s); swS = swT(s); swL = swF(s); end
        chain = {};
        % supply-side switching device
        if swS > 0
            swBlk{swS} = addBreaker(mdl, swName{swS}, pos(x, y, 50, 70), ...
                ifelse(cmd0(swS)==1,'closed','open'), true, p);
            chain{end+1} = swBlk{swS}; %#ok<AGROW>
        end
        % section current / voltage measurement
        measBlk{s} = addVI(mdl, sprintf('VI_S%d', s), pos(x+90, y, 50, 70));
        chain{end+1} = measBlk{s}; %#ok<AGROW>
        % cable (split at fault position if this is the faulted section)
        L = p.Lsec(s);
        if s == p.sim.faultSec
            la = addLine(mdl, sprintf('Cable_S%d_a', s), pos(x+180, y, 70, 70), p, L*p.sim.faultFrac);
            lb = addLine(mdl, sprintf('Cable_S%d_b', s), pos(x+310, y, 70, 70), p, L*(1-p.sim.faultFrac));
            chain = [chain, {la, lb}]; %#ok<AGROW>
            faultBlk = addFault(mdl, sprintf('Fault_S%d', s), pos(x+265, y+150, 60, 70), p);
        else
            ln = addLine(mdl, sprintf('Cable_S%d_%.1fkm', s, L), pos(x+230, y, 80, 70), p, L);
            chain{end+1} = ln; %#ok<AGROW>
        end
        % load-side switching device
        if swL > 0
            swBlk{swL} = addBreaker(mdl, swName{swL}, pos(x+430, y, 50, 70), ...
                ifelse(cmd0(swL)==1,'closed','open'), true, p);
            chain{end+1} = swBlk{swL}; %#ok<AGROW>
        end
        % wire the chain
        pconn(mdl, anchor{sup+1}, 'R', chain{1}, 'L');
        for c = 1:numel(chain)-1
            pconn(mdl, chain{c}, 'R', chain{c+1}, 'L');
        end
        if s == p.sim.faultSec
            pconn(mdl, la, 'R', faultBlk, 'L');
        end
        if lod == 0 || ~isempty(anchor{lod+1})
            pconn(mdl, chain{end}, 'R', anchor{lod+1}, 'R');   % close ring / join node
        else
            anchor{lod+1} = chain{end};
            % ---- node tee-off : (RMU VCB) -> VI -> DT -> VI -> 415 V load
            k = lod;  xt = x + 520;
            nodeVI{k} = addVI(mdl, sprintf('VI_N%d_11kV', k), pos(xt, y+130, 50, 70));
            pconn(mdl, anchor{lod+1}, 'R', nodeVI{k}, 'L');
            last = nodeVI{k};
            if isRing
                tee = addBreaker(mdl, sprintf('RMU%d_T_VCB', k), pos(xt, y+240, 50, 70), 'closed', false, p);
                pconn(mdl, last, 'R', tee, 'L');  last = tee;
            end
            Zd = p.node.DTZ(k);  Rd = Zd/sqrt(1+p.node.DTXR(k)^2);  Xd = Rd*p.node.DTXR(k);
            dt = addb(mdl, 'Three-Phase Transformer (Two Windings)', ...
                sprintf('DT%d_%dkVA_11_0.433kV', k, p.node.DTkVA(k)), pos(xt-5, y+350, 70, 80));
            setXfmr(dt, p.node.DTkVA(k)*1e3, p.f, p.Vmv, p.Vlv, Rd, Xd);
            pconn(mdl, last, 'R', dt, 'L');
            lvVI{k} = addVI(mdl, sprintf('VI_LV%d_415V', k), pos(xt, y+470, 50, 70));
            pconn(mdl, dt, 'R', lvVI{k}, 'L');
            Sdt = p.node.DTkVA(k)*1e3*p.loading;
            ld = addb(mdl, 'Three-Phase Series RLC Load', sprintf('Load%d_%.0fkW', k, Sdt*p.pf/1e3), ...
                pos(xt, y+580, 60, 70));
            trySet(ld, 'Configuration', 'Y (grounded)', 'NominalVoltage', num2str(p.Vlv_nom), ...
                'NominalFrequency', num2str(p.f), 'ActivePower', num2str(Sdt*p.pf), ...
                'InductivePower', num2str(Sdt*sqrt(1-p.pf^2)), 'CapacitivePower', '0');
            pconn(mdl, lvVI{k}, 'R', ld, 'L');
        end
        x = x + W;
    end
end

%% ---- Phase 2 : fixed breaker states (no protection) ------------------------
yC = max(rowY) + 800;
% fault command (Fault_status)
stp = add_block('simulink/Sources/Step', [mdl '/Fault_Command'], 'Position', pos(x0, yC, 40, 40));
stp = getfullname(stp);
trySet(stp, 'Time', num2str(p.sim.tFault), 'Before', '0', 'After', '1', 'SampleTime', num2str(Ts));
sline(mdl, stp, 1, faultBlk, 1);

% section currents -> Mux (logged only)
muxI = addMux(mdl, 'Mux_Isec', ns, pos(x0+120, yC+80, 10, 40*ns));
for s = 1:ns, sline(mdl, measBlk{s}, 2, muxI, s); end

% fixed breaker states: 1 = closed, 0 = open (the RMU normally open point)
for i = 1:nsw
    kc = add_block('simulink/Sources/Constant', [mdl '/Fixed_' swName{i}], ...
        'Position', pos(x0+520, yC+80+40*(i-1), 50, 30));
    kc = getfullname(kc);
    trySet(kc, 'Value', num2str(cmd0(i)));
    sline(mdl, kc, 1, swBlk{i}, 1);
end

%% ---- logging (To Workspace) and scopes ----------------------------------
xl = x0 + 900;  yl = yC;
toWS(mdl, 'Vbus',  vi11, 1, pos(xl, yl,     70, 30));
toWS(mdl, 'Ibus',  vi11, 2, pos(xl, yl+50,  70, 30));
toWS(mdl, 'Isec',  muxI, 1, pos(xl, yl+100, 70, 30));
muxV  = addMux(mdl, 'Mux_Vnode', N, pos(xl-150, yl+150, 10, 30*N));
muxIn = addMux(mdl, 'Mux_Inode', N, pos(xl-150, yl+400, 10, 30*N));
muxVl = addMux(mdl, 'Mux_Vlv',   N, pos(xl-150, yl+650, 10, 30*N));
muxIl = addMux(mdl, 'Mux_Ilv',   N, pos(xl-150, yl+900, 10, 30*N));
for k = 1:N
    sline(mdl, nodeVI{k}, 1, muxV, k);  sline(mdl, nodeVI{k}, 2, muxIn, k);
    sline(mdl, lvVI{k},   1, muxVl, k); sline(mdl, lvVI{k},   2, muxIl, k);
end
toWS(mdl, 'Vnode', muxV,  1, pos(xl, yl+150, 70, 30));
toWS(mdl, 'Inode', muxIn, 1, pos(xl, yl+400, 70, 30));
toWS(mdl, 'Vlv',   muxVl, 1, pos(xl, yl+650, 70, 30));
toWS(mdl, 'Ilv',   muxIl, 1, pos(xl, yl+900, 70, 30));
toWS(mdl, 'fault', stp, 1, pos(x0+120, yC,     70, 30));

scp = @(name, blk, port, ps) sline(mdl, blk, port, ...
    getfullname(add_block('simulink/Sinks/Scope', [mdl '/' name], 'Position', ps)), 1);
scp('Scope_Node_Voltages', muxV, 1, pos(xl+150, yl+150, 40, 40));
scp('Scope_Section_Currents', muxI, 1, pos(xl+150, yl+100, 40, 40));

%% ---- annotation ------------------------------------------------------------
if isRing
    txt = sprintf(['RMU-BASED 11 kV DISTRIBUTION (open ring, NOP = %s)\n' ...
        'Fault %s on S%d at t = %.2f s. No protection modelled: breakers stay in their fixed states.\n' ...
        'Switch order: %s'], swName{nopIdx}, p.sim.faultType, p.sim.faultSec, ...
        p.sim.tFault, strjoin(swName', ', '));
else
    txt = sprintf(['CONVENTIONAL RADIAL 11 kV DISTRIBUTION\n' ...
        'Fault %s on S%d at t = %.2f s. No protection modelled: the feeder breaker stays closed.'], ...
        p.sim.faultType, p.sim.faultSec, p.sim.tFault);
end
try
    a = Simulink.Annotation([mdl '/Model description']);
    a.Text = txt;
    try, a.Position = [30 -120 900 -20]; catch, try, a.Position = [30 -120]; catch, end, end
catch
    % annotation API not available - description is still in this file header
end

save_system(mdl, file);
fprintf('  built %-28s (%d sections, %d switching devices)\n', [mdl '.slx'], ns, nsw);
end

%% ======================== block helpers ==================================
function load_sps_libs()
for lib = {'powerlib','sps_lib','spsPowerguiLib'}
    try, load_system(lib{1}); catch, end
end
end

function src = libpath(name)
% resolve the library path of a Specialized Power Systems block (any release)
persistent cache
if isempty(cache), cache = containers.Map(); end
if isKey(cache, name), src = cache(name); return; end
cands = {};
switch name
    case 'powergui'
        cands = {'powerlib/powergui','spsPowerguiLib/powergui','sps_lib/powergui'};
    case 'Three-Phase Source'
        cands = {'powerlib/Electrical Sources/Three-Phase Source','sps_lib/Sources/Three-Phase Source'};
    case 'Three-Phase Breaker'
        cands = {'powerlib/Elements/Three-Phase Breaker','sps_lib/Power Grid Elements/Three-Phase Breaker'};
    case 'Three-Phase V-I Measurement'
        cands = {'powerlib/Measurements/Three-Phase V-I Measurement', ...
                 'sps_lib/Sensors and Measurements/Three-Phase V-I Measurement'};
    case 'Three-Phase PI Section Line'
        cands = {'powerlib/Elements/Three-Phase PI Section Line','sps_lib/Power Grid Elements/Three-Phase PI Section Line'};
    case 'Three-Phase Transformer (Two Windings)'
        cands = {'powerlib/Elements/Three-Phase Transformer (Two Windings)', ...
                 'sps_lib/Power Grid Elements/Three-Phase Transformer (Two Windings)'};
    case 'Three-Phase Series RLC Load'
        cands = {'powerlib/Elements/Three-Phase Series RLC Load','sps_lib/Passives/Three-Phase Series RLC Load'};
    case 'Three-Phase Fault'
        cands = {'powerlib/Elements/Three-Phase Fault','sps_lib/Power Grid Elements/Three-Phase Fault'};
end
src = '';
for i = 1:numel(cands)
    try, get_param(cands{i}, 'Handle'); src = cands{i}; break; catch, end
end
if isempty(src)                                   % fall back 1: search top libraries
    for lib = {'powerlib','sps_lib'}
        try
            r = find_system(lib{1}, 'LookUnderMasks','all', 'FollowLinks','on', 'Name', name);
            if ~isempty(r)
                [~, i] = min(cellfun(@numel, r));  src = r{i};  break;
            end
        catch
        end
    end
end
if isempty(src)                                   % fall back 2: scan SPS library files
    root = fullfile(matlabroot, 'toolbox', 'physmod', 'sps');
    files = [dir(fullfile(root, '**', '*.slx')); dir(fullfile(root, '**', '*.mdl'))];
    files = files(contains(lower({files.name}), 'lib'));
    for i = 1:numel(files)
        [~, lib] = fileparts(files(i).name);
        try
            load_system(lib);
            if ~strcmp(get_param(lib, 'BlockDiagramType'), 'library'), continue; end
            r = find_system(lib, 'LookUnderMasks','all', 'FollowLinks','on', 'Name', name);
            if ~isempty(r)
                [~, j] = min(cellfun(@numel, r));  src = r{j};  break;
            end
        catch
        end
    end
end
if isempty(src)
    error(['Block "%s" not found. Install Simscape Electrical (Specialized Power Systems) ' ...
           'and run  powerlib  once.'], name);
end
cache(name) = src;
end

function b = addb(mdl, libName, name, ps)
b = [mdl '/' name];
add_block(libpath(libName), b, 'Position', ps);
end

function b = addVI(mdl, name, ps)
b = addb(mdl, 'Three-Phase V-I Measurement', name, ps);
trySet(b, 'VoltageMeasurement', 'phase-to-ground', 'CurrentMeasurement', 'yes');
trySet(b, 'Vpu', 'off');  trySet(b, 'Ipu', 'off');
trySet(b, 'SetLabelV', 'off');  trySet(b, 'SetLabelI', 'off');
end

function b = addBreaker(mdl, name, ps, state, external, p)
b = addb(mdl, 'Three-Phase Breaker', name, ps);
trySet(b, 'SwitchA','on','SwitchB','on','SwitchC','on');
trySet(b, 'InitialState', state);
if external
    trySet(b, 'External', 'on');
else
    trySet(b, 'External', 'off');
    trySet(b, 'SwitchTimes', mat2str(10*p.sim.Tstop));   % never operates
end
trySet(b, 'BreakerResistance', '0.001', 'SnubberResistance', '1e6', 'SnubberCapacitance', 'inf');
end

function b = addLine(mdl, name, ps, p, L)
b = addb(mdl, 'Three-Phase PI Section Line', name, ps);
w = 2*pi*p.f;
trySet(b, 'Frequency', num2str(p.f), ...
    'Resistances', mat2str([p.cab.R1 p.cab.R0], 8), ...
    'Inductances', mat2str([p.cab.X1 p.cab.X0]/w, 8), ...
    'Capacitances', mat2str([p.cab.C1 p.cab.C0], 8), ...
    'Length', num2str(L, 8));
end

function b = addFault(mdl, name, ps, p)
b = addb(mdl, 'Three-Phase Fault', name, ps);
ft = upper(p.sim.faultType);
on = @(c) ifelse(any(ft == c), 'on', 'off');
trySet(b, 'FaultA', on('A'), 'FaultB', on('B'), 'FaultC', on('C'), 'GroundFault', on('G'));
trySet(b, 'External', 'on');
trySet(b, 'FaultResistance', num2str(p.sim.Rfault), 'GroundResistance', num2str(p.sim.Rground));
trySet(b, 'InitialStatus', '0');
end

function setXfmr(b, S, f, V1, V2, Rpu, Xpu)
trySet(b, 'Winding1Connection', 'Delta (D11)');
trySet(b, 'Winding2Connection', 'Yg');
trySet(b, 'UNITS', 'pu');
trySet(b, 'SetSaturation', 'off');
trySet(b, 'NominalPower', mat2str([S f]));
trySet(b, 'Winding1', mat2str([V1 Rpu/2 Xpu/2], 8));
trySet(b, 'Winding2', mat2str([V2 Rpu/2 Xpu/2], 8));
trySet(b, 'Rm', '500', 'Lm', '500');
end

function m = addMux(mdl, name, n, ps)
m = getfullname(add_block('simulink/Signal Routing/Mux', [mdl '/' name], ...
    'Position', ps, 'Inputs', num2str(n)));
end

function toWS(mdl, var, blk, port, ps)
t = getfullname(add_block('simulink/Sinks/To Workspace', [mdl '/' var '_toWS'], 'Position', ps));
trySet(t, 'VariableName', var, 'SaveFormat', 'Structure With Time', 'MaxDataPoints', 'inf');
sline(mdl, blk, port, t, 1);
end

function ok = trySet(blk, varargin)
ok = true;
for i = 1:2:numel(varargin)
    try
        set_param(blk, varargin{i}, varargin{i+1});
    catch
        ok = false;
    end
end
end

function r = pos(x, y, w, h)
r = [x y x+w y+h];
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end

%% ======================== wiring helpers =================================
function h = ports3(blk, side)
ph = get_param(blk, 'PortHandles');
if side == 'R', h = ph.RConn; o = ph.LConn; else, h = ph.LConn; o = ph.RConn; end
if numel(h) < 3, h = o; end
h = h(1:3);
end

function pconn(mdl, a, aSide, b, bSide)
pa = ports3(a, aSide);  pb = ports3(b, bSide);
for i = 1:3
    try
        add_line(mdl, pa(i), pb(i), 'autorouting', 'on');
    catch
        add_line(mdl, pa(i), pb(i));
    end
end
end

function sline(mdl, a, aport, b, bport)
pa = get_param(a, 'PortHandles');  pb = get_param(b, 'PortHandles');
try
    add_line(mdl, pa.Outport(aport), pb.Inport(bport), 'autorouting', 'on');
catch
    add_line(mdl, pa.Outport(aport), pb.Inport(bport));
end
end

