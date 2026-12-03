function prepare_models_R2026b(p)
%PREPARE_MODELS_R2026B  Check and patch the two Simscape Electrical (ee_lib)
%   models for MATLAB R2026b. Run this instead of build_simulink_models.
%
%   The models Radial_Distribution_11kV.slx and RMU_Distribution_11kV.slx must
%   already be in this folder (your own R2026b models). For each model this
%   function:
%     1. saves a backup   (*_backup_before_R2026b.slx, made once)
%     2. removes protection: the relay / FPI chart, the command delay and the
%        protection logs. Each breaker is then driven by a fixed constant:
%        closed, except the RMU normally open point, which is open.
%     3. sets StopTime, fixed step (= Ts) and the fault block
%        (three-phase fault on the faulted section at t = p.sim.tFault)
%     4. installs the measurement-based fault detector (install_fault_detector):
%        a current sensor in series with each physical fault branch, the
%        Fault_Detector subsystem, loggers fault / faultSec / Ifault / IfaultRms
%        and the live status text. Indication only: it drives no breaker.
%        Safe to repeat: the detector is rebuilt, never duplicated or lost.
%     5. checks the logged signals, cables, source, transformers and loads
%        against rmu_params.m and prints [OK] / [WARN] / [NOTE] lines
%
%   Supported fault sections: those with a physical, instrumented fault branch
%   in both models (p.det.sections; the supplied models have S3 only). Any
%   other p.sim.faultSec is rejected with an error before a model is touched.
%   p.sim.faultEnable = false gives a healthy run (no fault injected).
%
%   Nothing is built from scratch, so no Specialized Power Systems blocks
%   (powerlib / powergui) are needed.
%
%   Usage:  prepare_models_R2026b          (uses rmu_params)
%           prepare_models_R2026b(p)

if nargin < 1, p = rmu_params(); end
here = fileparts(mfilename('fullpath'));
checkFaultSection(p);
checkPathLength(here, p);
nWarn = 0;
nWarn = nWarn + patchModel(p, fullfile(here, [p.sim.mdlRadial '.slx']), 'radial');
nWarn = nWarn + patchModel(p, fullfile(here, [p.sim.mdlRMU    '.slx']), 'rmu');
if nWarn == 0
    fprintf('\nAll checks passed. Next: run run_simulink_studies.\n');
else
    fprintf('\n%d item(s) flagged [WARN]: check them in the model before trusting the results.\n', nWarn);
end
end

%% ========================================================================
function nWarn = patchModel(p, file, cfg)
nWarn = 0;
[~, mdl] = fileparts(file);
fprintf('\n=== %s  (%s) ===\n', mdl, cfg);
if ~exist(file, 'file')
    error('prepare_models_R2026b:missing', ...
        ['Model not found: %s\n' ...
         'Copy your R2026b model into this folder and name it %s.slx ' ...
         '(see RUN_ON_R2026b.md).'], file, mdl);
end
bak = fullfile(fileparts(file), [mdl '_backup_before_R2026b.slx']);
if ~exist(bak, 'file')
    copyfile(file, bak);
    fprintf('  backup saved: %s\n', [mdl '_backup_before_R2026b.slx']);
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(file);

Ts  = p.sim.Ts;
isR = strcmp(cfg, 'rmu');
ns  = p.N + isR;                                  % feeder sections
nsw = ifelse(isR, 2*p.N + 2, 1);                  % switching devices
nopDev = ifelse(isR, 2*(p.NOPsec-1) + 1, 0);      % device index of the NOP (1-based)

%% 1. simulation settings --------------------------------------------------
[ok1, m1] = setp(mdl, 'StopTime', num2str(p.sim.Tstop));
[ok2, m2] = setp(mdl, 'FixedStep', num2str(Ts));
report(ok1 && ok2, sprintf('stop time %.2f s, fixed step %g s', p.sim.Tstop, Ts), ...
    [m1 m2], 'WARN'); nWarn = nWarn + ~(ok1 && ok2);

%% 2. remove protection ----------------------------------------------------
delNames = {'Protection_FDIR','CB_Open_Delay','Demux_CB_vT','Scope_CB_Status', ...
            'Scope_Section_Irms','cmd_toWS','trip_toWS','fpi_toWS','Irms_toWS'};
nDel = 0;
for i = 1:numel(delNames)
    if blockExists([mdl '/' delNames{i}])
        delete_block([mdl '/' delNames{i}]);
        nDel = nDel + 1;
    end
end
fprintf('  [OK]   protection removed: %d blocks deleted (relay chart, command delay, FPI and protection logs)\n', nDel);

% each breaker command becomes a fixed constant: 0 = closed, 1 = open (NOP)
for k = 1:nsw
    swName = swNameOf(k, p.N, isR);
    sl = [mdl '/SL2PS_' swName];
    if ~blockExists(sl)
        report(false, sprintf('converter SL2PS_%s not found', swName), '', 'WARN');
        nWarn = nWarn + 1; continue;
    end
    cb = [mdl '/Fixed_' swName];
    if blockExists(cb), delete_block(cb); end   % also removes its old line
    % the converter input may still be wired to the old command signal:
    % remove that wire so the fixed constant can take the port
    ph = get_param(sl, 'PortHandles');
    ln = get_param(ph.Inport(1), 'Line');
    if ln ~= -1, delete_line(ln); end
    add_block('simulink/Sources/Constant', cb, 'Value', num2str(double(k == nopDev)));
    try
        add_line(mdl, get_param(cb,'PortHandles').Outport(1), ...
                      get_param(sl,'PortHandles').Inport(1), 'autorouting', 'on');
    catch ME
        report(false, sprintf('could not connect %s', swName), ME.message, 'WARN');
        nWarn = nWarn + 1;
    end
end
fprintf('  [OK]   %d breakers driven by fixed states (closed; NOP open = %s)\n', nsw, ...
    ifelse(isR, swNameOf(nopDev, p.N, isR), 'none'));

%% 2b. measurement-based fault detector (indication only) ---------------------
[secOK, w] = install_fault_detector(mdl, p);
nWarn = nWarn + w;
if p.sim.faultEnable && ~ismember(p.sim.faultSec, secOK)
    close_system(mdl, 0);                      % nothing saved
    error('prepare_models_R2026b:faultSecModel', ...
        ['p.sim.faultSec = %d, but %s has no verified, instrumented fault branch in S%d ' ...
         '(found: %s). Fault S%d cannot be injected or indicated in this model. ' ...
         'Use p.sim.faultSec = %d, or add a split cable Cable_S%d_a / Cable_S%d_b with a ' ...
         'Fault_S%d block on the split node and add %d to p.det.sections.'], ...
        p.sim.faultSec, mdl, p.sim.faultSec, mat2str(secOK), p.sim.faultSec, ...
        p.det.sections(1), p.sim.faultSec, p.sim.faultSec, p.sim.faultSec, p.sim.faultSec);
end

%% 3. fault blocks ----------------------------------------------------------
% Only the fault block of the selected section is armed; any other fault
% block (and every block in a healthy run) gets a start time that is never
% reached. The detector does not use this time: it sees only the measured
% fault-branch current.
tNever = 1e6;
fbs = findRef(mdl, 'ee_lib/Utilities/Fault (Three-Phase)');
if isempty(fbs)
    report(false, 'fault block not found (ee_lib Fault (Three-Phase))', '', 'WARN');
    nWarn = nWarn + 1;
end
for iF = 1:numel(fbs)
    fb = fbs{iF};
    kF = str2double(regexp(get_param(fb, 'Name'), '(?<=^Fault_S)\d+$', 'match', 'once'));
    armed = p.sim.faultEnable && isequal(kF, p.sim.faultSec);
    wantG = contains(upper(p.sim.faultType), 'G');
    ftName = '?';
    try
        ftName = enumValue('ee.enum.fault_type_option', @(k) faultMatch(k, wantG));
        [ok, msg] = setEnum(fb, 'fault_type_option', 'ee.enum.fault_type_option', ftName);
    catch ME
        ok = false; msg = ME.message;
    end
    report(ok, sprintf('fault type = %s (%s)', p.sim.faultType, ftName), msg, 'WARN');
    nWarn = nWarn + ~ok;

    try
        enName = enumValue('ee.enum.enable', @(k) strcmp(k, 'yes'));
        [ok, msg] = setEnum(fb, 'enable_temporal_fault', 'ee.enum.enable', enName);
    catch ME
        ok = false; msg = ME.message;
    end
    report(ok, 'temporal fault enabled', msg, 'WARN');
    nWarn = nWarn + ~ok;

    [ok1, m1] = setp(fb, 'fault_start_time', num2str(ifelse(armed, p.sim.tFault, tNever), 17));
    [ok2, m2] = setp(fb, 'R_pn_fault', num2str(p.sim.Rfault));
    [ok3, m3] = setp(fb, 'R_ng_fault', num2str(p.sim.Rground));
    if armed
        okMsg = sprintf('%s armed: fault injected at t = %.4f s, Rf = %g ohm, Rg = %g ohm', ...
            get_param(fb, 'Name'), p.sim.tFault, p.sim.Rfault, p.sim.Rground);
    else
        okMsg = sprintf('%s not armed (healthy / other section): start time %g s, never reached', ...
            get_param(fb, 'Name'), tNever);
    end
    report(ok1 && ok2 && ok3, okMsg, [m1 m2 m3], 'WARN');
    nWarn = nWarn + ~(ok1 && ok2 && ok3);
end

%% 4. logged signals used by sim_post.m --------------------------------------
tw = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'ToWorkspace');
vars = cellfun(@(b) get_param(b, 'VariableName'), tw, 'UniformOutput', false);
need = {'Vbus','Ibus','Isec','Vnode','Inode','Vlv','Ilv','fault','faultSec','Ifault','IfaultRms'};
miss = setdiff(need, vars);
report(isempty(miss), sprintf('%d logged signals present for sim_post', numel(need)), ...
    ['missing: ' strjoin(miss, ', ')], 'WARN');
nWarn = nWarn + ~isempty(miss);

%% 5. cables -----------------------------------------------------------------
Rexp = p.cab.R1 + (p.cab.R0 - p.cab.R1)/3;       % physical-line equivalent (ohm/km)
lines = findRef(mdl, 'ee_lib/Passive/Lines/Transmission Line (Three-Phase)');
okLen = [p.Lsec(1:ns), p.Lsec(1:ns)*p.sim.faultFrac, p.Lsec(1:ns)*(1-p.sim.faultFrac)];
badR = 0; badL = 0; nCl = 0;
for i = 1:numel(lines)
    % Simulink rejects zero line-to-line capacitance. The data only gives the
    % ground capacitance (Cg), so Cl is set to a negligible positive value.
    Cl = str2double(get_param(lines{i}, 'Cl'));
    if ~(Cl > 0)
        [ok, msg] = setp(lines{i}, 'Cl', '1e-9');
        if ok, nCl = nCl + 1; else, fprintf('  [WARN] could not set Cl on %s: %s\n', lines{i}, msg); nWarn = nWarn + 1; end
    end
    R = str2double(get_param(lines{i}, 'R'));
    L = str2double(get_param(lines{i}, 'length'));
    if abs(R - Rexp) > 1e-3, badR = badR + 1; end
    if ~any(abs(okLen - L) < 1e-6), badL = badL + 1; end
end
if nCl > 0
    fprintf('  [OK]   line-line capacitance Cl set to 1e-9 F/km on %d cable(s) (was zero; Simulink requires > 0)\n', nCl);
end
report(badR == 0, sprintf('%d cables: R = %.4f ohm/km, as derived from rmu_params R1/R0', ...
    numel(lines), Rexp), sprintf('%d cable(s) with different R (expected %.4f ohm/km)', badR, Rexp), 'WARN');
nWarn = nWarn + (badR > 0);
report(badL == 0 && numel(lines) == ns + 1, ...
    sprintf('cable lengths match rmu_params (%d cable blocks, faulted section split)', numel(lines)), ...
    sprintf('%d length mismatch(es); expected %d cable blocks', badL, ns+1), 'WARN');
nWarn = nWarn + ~(badL == 0 && numel(lines) == ns + 1);

%% 6. source -----------------------------------------------------------------
src = findRef(mdl, 'ee_lib/Sources/Voltage Source (Three-Phase)');
if ~isempty(src)
    s = src{1};
    V   = str2double(get_param(s, 'vline_rms'));
    Ssc = str2double(get_param(s, 'SShortCircuit'));
    XR  = str2double(get_param(s, 'XR'));
    good = abs(V - p.Vslack*p.Vhv) < 1 && abs(Ssc - p.src.Ssc) < 1 && abs(XR - p.src.XR) < 1e-9;
    report(good, sprintf('grid: %.0f V, Ssc = %.0f MVA, X/R = %g', V, Ssc/1e6, XR), ...
        sprintf('expected %.0f V, %.0f MVA, X/R %g', p.Vslack*p.Vhv, p.src.Ssc/1e6, p.src.XR), 'WARN');
    nWarn = nWarn + ~good;
end

%% 7. transformers -----------------------------------------------------------
xf = findRef(mdl, 'ee_lib/Passive/Transformers/Two-Winding Transformer (Three-Phase)');
expX = [p.T1.S, p.T1.Z/sqrt(1+p.T1.XR^2)/2];
for k = 1:p.N
    expX = [expX; p.node.DTkVA(k)*1e3, p.node.DTZ(k)/sqrt(1+p.node.DTXR(k)^2)/2]; %#ok<AGROW>
end
nBad = 0;
for i = 1:numel(xf)
    S  = str2double(get_param(xf{i}, 'SRated'));
    Rp = str2double(get_param(xf{i}, 'pu_Rw1'));
    hit = any(abs(expX(:,1) - S) < 1 & abs(expX(:,2) - Rp) < 1e-6);
    if ~hit
        nBad = nBad + 1;
        fprintf('  [NOTE] %s: SRated %g VA, pu_Rw1 %.5f not in rmu_params\n', xf{i}, S, Rp);
    end
    if i == 1
        w1 = get_param(xf{i}, 'Winding1Connection');
        w2 = get_param(xf{i}, 'Winding2Connection');
        fprintf('  [NOTE] transformer windings are %s / %s (rmu_params does not specify a vector group)\n', ...
            erase(w1, 'ee.enum.windingconnection.'), erase(w2, 'ee.enum.windingconnection.'));
    end
end
report(nBad == 0, sprintf('%d transformers match rmu_params (rating and impedance)', numel(xf)), ...
    sprintf('%d transformer(s) differ, see NOTE lines', nBad), 'WARN');
nWarn = nWarn + (nBad > 0);

%% 8. consumer loads ---------------------------------------------------------
lds = findRef(mdl, 'ee_lib/Passive/RLC Assemblies/Wye-Connected Load');
Pexp = p.node.DTkVA*1e3*p.loading*p.pf;
nBad = 0;
for i = 1:numel(lds)
    P = str2double(get_param(lds{i}, 'P'));
    if ~any(abs(Pexp - P) < 1)
        nBad = nBad + 1;
    end
end
report(nBad == 0, sprintf('%d consumer loads match rmu_params (%.0f kW ... %.0f kW)', ...
    numel(lds), min(Pexp)/1e3, max(Pexp)/1e3), sprintf('%d load(s) differ', nBad), 'WARN');
nWarn = nWarn + (nBad > 0);

%% save ----------------------------------------------------------------------
save_system(mdl, file);
close_system(mdl, 0);
fprintf('  saved %s.slx\n', mdl);
end

%% ========================================================================
%  helpers
%% ========================================================================
function checkPathLength(here, p)
% Windows file calls can fail on paths of 260+ characters: exist() then
% reports an existing backup as missing and copyfile would overwrite it.
% Stop before any file is touched.
names = {[p.sim.mdlRadial '_backup_before_R2026b.slx'], [p.sim.mdlRMU '_backup_before_R2026b.slx']};
longest = max(cellfun(@(n) numel(fullfile(here, n)), names));
if ispc && longest >= 260
    error('prepare_models_R2026b:pathTooLong', ...
        ['The project folder path is too long for Windows (%d characters with the file name; ' ...
         'the limit is 259). Move the project to a shorter folder, for example C:\\RMU_Project, ' ...
         'and run again. Nothing was changed.'], longest);
end
end

function checkFaultSection(p)
% reject unsupported fault settings before any model is opened
sup = p.det.sections;
k   = p.sim.faultSec;
if ~(isscalar(k) && isnumeric(k) && k == round(k) && ismember(k, sup))
    labs = strjoin(arrayfun(@(s) fault_section_label(s, p), sup, 'UniformOutput', false), ', ');
    error('prepare_models_R2026b:faultSec', ...
        ['p.sim.faultSec = %s is not supported. Supported fault sections: %s.\n' ...
         'Only these sections have a physical Fault_Sk block on a split cable with a ' ...
         'current sensor in its branch, so only they can be faulted and indicated. ' ...
         'Changing p.sim.faultSec does not move the physical fault.\n' ...
         'Fix: set p.sim.faultSec = %d in rmu_params.m (or p.sim.faultEnable = false for a ' ...
         'healthy run). To add section k, split Cable_Sk into Cable_Sk_a / Cable_Sk_b with ' ...
         'a Fault_Sk block on the split node in BOTH models, then add k to p.det.sections.'], ...
        mat2str(k), labs, sup(1));
end
if p.sim.faultEnable && ~(p.sim.tFault > 0 && p.sim.tFault < p.sim.Tstop - p.det.Twin - p.det.Tpersist)
    error('prepare_models_R2026b:tFault', ...
        ['p.sim.tFault = %g s: the injection time must be > 0 and leave at least one RMS ' ...
         'window plus the persistence time before StopTime (%g s).'], p.sim.tFault, p.sim.Tstop);
end
end

function name = swNameOf(k, N, isR)
% name of switching device k, same numbering as build_simulink_models.m
if ~isR, name = 'CB_A'; return; end
nsw = 2*N + 2;
if k == 1,        name = 'CB_A';
elseif k == nsw,  name = 'CB_B';
elseif mod(k,2)==0, name = sprintf('RMU%d_L', k/2);
else,             name = sprintf('RMU%d_R', (k-1)/2);
end
end

function report(ok, okMsg, badMsg, level)
if ok
    fprintf('  [OK]   %s\n', okMsg);
else
    if isempty(badMsg), badMsg = okMsg; end
    fprintf('  [%s] %s\n', level, badMsg);
end
end

function [ok, msg] = setp(blk, param, value)
ok = true; msg = '';
try
    set_param(blk, param, value);
catch ME
    ok = false; msg = sprintf('  %s: %s', param, ME.message);
end
end

function [ok, msg] = setEnum(blk, param, cls, name)
% try the full enum value first (as stored in the file), then the short name
[ok, msg] = setp(blk, param, [cls '.' name]);
if ~ok
    [ok, msg] = setp(blk, param, name);
end
end

function name = enumValue(cls, matchFn)
% pick the enum member of a Simscape Electrical enum class that matches matchFn
E = enumeration(cls);
nm = arrayfun(@char, E, 'UniformOutput', false);
keys = lower(regexprep(nm, '[^A-Za-z0-9]', ''));
hit = find(cellfun(matchFn, keys));
if isempty(hit)
    error('prepare_models_R2026b:enum', 'no matching value in %s. Options: %s', ...
        cls, strjoin(nm, ', '));
end
name = nm{hit(1)};
end

function tf = faultMatch(k, wantG)
threeP = contains(k, 'abc') || contains(k, 'three') || contains(k, '3ph');
if wantG
    tf = threeP && contains(k, 'g');
else
    tf = threeP && ~contains(k, 'g');
end
end

function out = findRef(mdl, ref)
out = find_system(mdl, 'SearchDepth', 1, 'ReferenceBlock', ref);
end

function tf = blockExists(path)
try
    get_param(path, 'Handle');
    tf = true;
catch
    tf = false;
end
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
