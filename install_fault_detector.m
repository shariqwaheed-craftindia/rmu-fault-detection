function [secOK, nWarn] = install_fault_detector(mdl, p)
%INSTALL_FAULT_DETECTOR  Add measurement-based fault detection and section
%   indication to a LOADED ee_lib model (Radial or RMU). Idempotent: it can be
%   run any number of times on the same model; every run rebuilds the detector
%   from scratch and leaves exactly one copy.
%
%   [secOK, nWarn] = install_fault_detector(mdl, p)
%     secOK : sections whose physical fault branch was found, verified and
%             instrumented (the sections the detector can report)
%     nWarn : number of [WARN] lines printed
%
%   What it does (indication and logging only, nothing drives a breaker):
%   1. For every ee_lib "Fault (Three-Phase)" block named Fault_Sk it checks
%      that the block is physically wired to the split node between
%      Cable_Sk_a and Cable_Sk_b (section k). It then puts a three-phase
%      current sensor I_Fault_Sk in series with that fault branch
%      (split node -> I_Fault_Sk -> Fault_Sk), once.
%   2. It rebuilds the subsystem Fault_Detector: for each branch, the
%      one-cycle trailing RMS of each phase, pickup at p.det.Ipickup on the
%      largest phase, pickup held for p.det.Tpersist, then latched. The
%      section code is k of the branch that picked up first (0 = no fault).
%   3. Logs: fault (measured flag 0/1), faultSec (section code),
%      Ifault (instantaneous fault-branch currents), IfaultRms.
%      Shows: Display block (section code), Scope_Fault_Detector, and an
%      annotation that reads "No fault detected" / "Fault detected — Sk (..)"
%      while the model runs (StartFcn + one Assertion per branch).
%   4. Deletes the old Fault_Status Step block; the logger "fault" is now the
%      measured flag.
%   5. Checks that every breaker / switch command (SL2PS_* input) is still a
%      Constant block, i.e. the detector has no path to any switching device.

Ts    = p.sim.Ts;
nWin  = round(p.det.Twin / Ts);          % samples in the RMS window
nPers = round(p.det.Tpersist / Ts);      % samples the pickup must persist
nWarn = 0;
secOK = [];

%% 0. remove everything a previous run of this function added (idempotency)
oldBlocks = [{'Fault_Detector','Fault_Status','Mux_Ifault','Ifault_toWS', ...
              'IfaultRms_toWS','faultSec_toWS','Fault_Section_Display', ...
              'Scope_Fault_Detector'}, ...
             prefixed(mdl, 'Fault_Event_S'), prefixed(mdl, 'Not_Event_S')];
for i = 1:numel(oldBlocks)
    deleteBlockAndLines([mdl '/' oldBlocks{i}]);
end
fw = [mdl '/fault_toWS'];
if blockExists(fw)
    deletePortLines(fw);                      % was fed by the Fault_Status step
else
    add_block('simulink/Sinks/To Workspace', fw);
end
set_param(fw, 'VariableName', 'fault', 'SaveFormat', 'Structure With Time', ...
    'MaxDataPoints', 'inf', 'SampleTime', '-1');
deleteAnnotations(mdl, {'FaultStatusIndicator', 'FaultDetectorLegend'});

%% 1. find, verify and instrument the physical fault branches
fbs = find_system(mdl, 'SearchDepth', 1, 'ReferenceBlock', 'ee_lib/Utilities/Fault (Three-Phase)');
for i = 1:numel(fbs)
    fb  = fbs{i};
    nm  = get_param(fb, 'Name');
    tok = regexp(nm, '^Fault_S(\d+)$', 'tokens', 'once');
    if isempty(tok)
        fprintf('  [WARN] fault block "%s" is not named Fault_S<k>; it is not instrumented\n', nm);
        nWarn = nWarn + 1; continue;
    end
    k  = str2double(tok{1});
    ca = sprintf('%s/Cable_S%d_a', mdl, k);
    cb = sprintf('%s/Cable_S%d_b', mdl, k);
    sn = sprintf('%s/I_Fault_S%d', mdl, k);
    cv = sprintf('%s/PS2SL_I_Fault_S%d', mdl, k);
    if ~blockExists(ca) || ~blockExists(cb)
        fprintf('  [WARN] %s: Cable_S%d_a / Cable_S%d_b not found; branch not instrumented\n', nm, k, k);
        nWarn = nWarn + 1; continue;
    end
    pF  = ph(fb).LConn(1);
    pCa = ph(ca).RConn(1);
    pCb = ph(cb).LConn(1);

    if ~blockExists(sn)
        % the fault must sit on the split node of section k, nothing else
        % (port-level PortConnectivity, checked from all three ports)
        hF = get_param(fb, 'Handle'); hA = get_param(ca, 'Handle'); hB = get_param(cb, 'Handle');
        nF = portNeighbours(pF); nA = portNeighbours(pCa); nB = portNeighbours(pCb);
        if ~(sameSet(nF, [hA hB]) && sameSet(nA, [hB hF]) && sameSet(nB, [hA hF]))
            fprintf(['  [WARN] %s: the split node of S%d must join exactly Cable_S%d_a (right end), ' ...
                     'Cable_S%d_b (left end) and %s; found %s / %s / %s. Not instrumented\n'], ...
                     nm, k, k, k, nm, names(nF), names(nA), names(nB));
            nWarn = nWarn + 1; continue;
        end
        % remove every line segment of the split node (a branched line can
        % need more than one delete_line), then confirm the three ports are free
        for n = 1:20
            l = [get_param(pF,'Line') get_param(pCa,'Line') get_param(pCb,'Line')];
            l = l(l ~= -1);
            if isempty(l), break; end
            try, delete_line(l(1)); catch, end
        end
        if any([get_param(pF,'Line') get_param(pCa,'Line') get_param(pCb,'Line')] ~= -1)
            error('install_fault_detector:split', 'could not clear the split node of S%d in %s', k, mdl);
        end
        posF = get_param(fb, 'Position');
        add_block([mdl '/I_S1'], sn, ...          % copy of the model's own ee_lib current sensor
            'Position', [posF(3)+40, posF(2)-90, posF(3)+90, posF(2)-30]);
        add_block([mdl '/PS2SL_I_S1'], cv, ...    % copy of a PS-Simulink converter (unit A)
            'Position', [posF(3)+40, posF(2)+10, posF(3)+80, posF(2)+32]);
        add_line(mdl, pCa, pCb, 'autorouting', 'on');
        add_line(mdl, pCa, ph(sn).LConn(1), 'autorouting', 'on');
        add_line(mdl, ph(sn).RConn(2), pF, 'autorouting', 'on');
        add_line(mdl, ph(sn).RConn(1), ph(cv).LConn(1), 'autorouting', 'on');
        fprintf('  [OK]   current sensor I_Fault_S%d inserted in series with %s\n', k, nm);
    end
    % verify the (new or existing) chain: split node -> sensor -> fault -> converter
    okChain = connected(ph(sn).LConn(1), pCa) && connected(ph(sn).LConn(1), pCb) ...
           && connected(ph(sn).RConn(2), pF) && blockExists(cv) ...
           && connected(ph(sn).RConn(1), ph(cv).LConn(1)) && connected(pCa, pCb);
    if ~okChain
        fprintf('  [WARN] fault branch of S%d is not wired split node -> I_Fault_S%d -> %s; not used\n', k, k, nm);
        nWarn = nWarn + 1; continue;
    end
    lh = get_param(cv, 'LineHandles');         % its Simulink output is re-made below
    for h = lh.Outport(lh.Outport ~= -1)
        try, delete_line(h); catch, end
    end
    secOK(end+1) = k; %#ok<AGROW>
end
secOK = sort(secOK);
nb = numel(secOK);
if nb == 0
    fprintf('  [WARN] no instrumented fault branch: detector not built\n');
    nWarn = nWarn + 1;
    return;
end
fprintf('  [OK]   fault branches verified and instrumented: %s\n', ...
    strjoin(arrayfun(@(k) fault_section_label(k, p), secOK, 'UniformOutput', false), ', '));

%% 2. detector subsystem ------------------------------------------------------
x0 = 680; y0 = 1500;                               % free area under the loggers
det = [mdl '/Fault_Detector'];
add_block('simulink/Ports & Subsystems/Subsystem', det, ...
    'Position', [x0+120, y0, x0+300, y0 + 60 + 30*nb]);
delete_line(det, 'In1/1', 'Out1/1');
delete_block([det '/In1']); delete_block([det '/Out1']);
set_param(det, 'BackgroundColor', 'yellow');
buildDetector(det, secOK, nWin, nPers, p.det.Ipickup, Ts);

%% 3. top-level wiring, logging and display ----------------------------------
if nb > 1
    add_block('simulink/Signal Routing/Mux', [mdl '/Mux_Ifault'], 'Inputs', num2str(nb), ...
        'Position', [x0+40, y0, x0+45, y0 + 30*nb]);
end
for j = 1:nb
    cv = sprintf('%s/PS2SL_I_Fault_S%d', mdl, secOK(j));
    set_param(cv, 'Position', [x0-60, y0 + 30*(j-1), x0-20, y0 + 30*(j-1) + 22]);
    add_line(mdl, sprintf('PS2SL_I_Fault_S%d/1', secOK(j)), sprintf('Fault_Detector/%d', j), 'autorouting', 'on');
    if nb > 1
        add_line(mdl, sprintf('PS2SL_I_Fault_S%d/1', secOK(j)), sprintf('Mux_Ifault/%d', j), 'autorouting', 'on');
    end
end
ifSrc = ifelse(nb > 1, 'Mux_Ifault/1', sprintf('PS2SL_I_Fault_S%d/1', secOK(1)));
toWS(mdl, 'Ifault_toWS', 'Ifault', [x0+120, y0-60, x0+190, y0-30]);
add_line(mdl, ifSrc, 'Ifault_toWS/1', 'autorouting', 'on');

set_param(fw, 'Position', [x0+420, y0, x0+490, y0+30]);
add_line(mdl, 'Fault_Detector/1', 'fault_toWS/1', 'autorouting', 'on');
toWS(mdl, 'faultSec_toWS', 'faultSec', [x0+420, y0+45, x0+490, y0+75]);
add_line(mdl, 'Fault_Detector/2', 'faultSec_toWS/1', 'autorouting', 'on');
toWS(mdl, 'IfaultRms_toWS', 'IfaultRms', [x0+420, y0+90, x0+490, y0+120]);
add_line(mdl, 'Fault_Detector/3', 'IfaultRms_toWS/1', 'autorouting', 'on');

add_block('simulink/Sinks/Display', [mdl '/Fault_Section_Display'], ...
    'Position', [x0+560, y0+40, x0+660, y0+80], 'Format', 'short');
add_line(mdl, 'Fault_Detector/2', 'Fault_Section_Display/1', 'autorouting', 'on');

add_block('simulink/Sinks/Scope', [mdl '/Scope_Fault_Detector'], ...
    'Position', [x0+560, y0+100, x0+600, y0+160]);
try, set_param([mdl '/Scope_Fault_Detector'], 'NumInputPorts', '3'); catch, end
add_line(mdl, 'Fault_Detector/3', 'Scope_Fault_Detector/1', 'autorouting', 'on');
add_line(mdl, 'Fault_Detector/1', 'Scope_Fault_Detector/2', 'autorouting', 'on');
add_line(mdl, 'Fault_Detector/2', 'Scope_Fault_Detector/3', 'autorouting', 'on');

% one Assertion per branch: it fails for exactly one sample, when that branch's
% measured flag latches, and its callback updates the status annotation
for j = 1:nb
    k  = secOK(j);
    yj = y0 + 190 + 40*(j-1);
    nt = sprintf('Not_Event_S%d', k);
    as = sprintf('Fault_Event_S%d', k);
    add_block('simulink/Logic and Bit Operations/Logical Operator', [mdl '/' nt], ...
        'Operator', 'NOT', 'Position', [x0+420, yj, x0+450, yj+25]);
    add_block('simulink/Model Verification/Assertion', [mdl '/' as], ...
        'Position', [x0+500, yj, x0+530, yj+25]);
    try
        set_param([mdl '/' as], 'StopWhenAssertionFail', 'off', ...
            'AssertionFailFcn', sprintf('try, fault_status_indicator(''%s'',''detected'',%d); catch, end', mdl, k));
        try, set_param([mdl '/' as], 'Enabled', 'on'); catch, end
    catch ME
        fprintf('  [WARN] live status callback for S%d not set (%s); flag, section display and logs still work\n', k, ME.message);
        nWarn = nWarn + 1;
    end
    add_line(mdl, sprintf('Fault_Detector/%d', 3 + j), [nt '/1'], 'autorouting', 'on');
    add_line(mdl, [nt '/1'], [as '/1'], 'autorouting', 'on');
end
try, set_param(mdl, 'AssertControl', 'UseLocalSettings'); catch, end

% status annotation (rewritten while the model runs) and a fixed legend
codes = strjoin(arrayfun(@(k) sprintf('%d = %s', k, statusText(k, p)), secOK, 'UniformOutput', false), ';  ');
addNote(mdl, 'FaultStatusIndicator', ['FAULT DETECTOR STATUS:  ' statusText(0, p)], ...
    [x0+120, y0-150], 14, 'bold', '[0.8 1 0.8]');
addNote(mdl, 'FaultDetectorLegend', sprintf([ ...
    'Fault detector - indication only (drives no breaker or switch).\n' ...
    'Input: measured fault-branch current (I_Fault_Sk sensors).\n' ...
    'Pickup %g A rms (%g ms window), must persist %g ms, then latched.\n' ...
    'Fault_Section_Display: 0 = No fault detected;  %s.\n' ...
    'Logs: fault (flag), faultSec (section), Ifault, IfaultRms.'], ...
    p.det.Ipickup, 1e3*nWin*Ts, 1e3*nPers*Ts, codes), [x0+700, y0], 10, 'normal', 'white');

% StartFcn resets the status text at the start of every run (idempotent)
call = sprintf('try, fault_status_indicator(''%s'',''reset''); catch, end', mdl);
sf = get_param(mdl, 'StartFcn');
sf = regexprep(sf, 'try, fault_status_indicator\([^\n]*?catch, end\s*', '');
set_param(mdl, 'StartFcn', strtrim([sf newline call]));

fprintf('  [OK]   detector built: pickup %g A rms, window %d samples (%g ms), persistence %d samples (%g ms), latched\n', ...
    p.det.Ipickup, nWin, 1e3*nWin*Ts, nPers, 1e3*nPers*Ts);
fprintf('  [OK]   old Fault_Status step removed; logger "fault" = measured flag, "faultSec" = detected section\n');

%% 4. the detector must not reach any switching device -----------------------
sl = find_system(mdl, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^SL2PS_');
bad = {};
for i = 1:numel(sl)
    l = get_param(sl{i}, 'LineHandles');
    if isempty(l.Inport) || l.Inport(1) == -1, bad{end+1} = get_param(sl{i}, 'Name'); continue; end %#ok<AGROW>
    s = get_param(l.Inport(1), 'SrcBlockHandle');
    if s == -1 || ~strcmp(get_param(s, 'BlockType'), 'Constant')
        bad{end+1} = get_param(sl{i}, 'Name'); %#ok<AGROW>
    end
end
if isempty(bad)
    fprintf('  [OK]   all %d switching-device commands are Constant blocks: the detector drives no breaker\n', numel(sl));
else
    fprintf('  [WARN] not driven by a Constant: %s\n', strjoin(bad, ', '));
    nWarn = nWarn + 1;
end
end

%% ========================================================================
function buildDetector(det, secOK, nWin, nPers, Ipk, Ts)
% Builds the detector logic inside subsystem DET with basic Simulink blocks.
nb = numel(secOK);
T  = num2str(Ts, 17);
B  = @(n) [det '/' n];
y  = @(j) 40 + 160*(j-1);
yo = y(nb) + 180;
% outports 1..3 first, so the per-branch event outports get numbers 4, 5, ..
% and the inports 1..nb follow the order of secOK (ports are numbered in the
% order they are added)
add_block('simulink/Sinks/Out1', B('fault_flag'),    'Position', [1380 5 1410 19]);
add_block('simulink/Sinks/Out1', B('fault_section'), 'Position', [1380 55 1410 69]);
add_block('simulink/Sinks/Out1', B('Ifault_rms'),    'Position', [1380 yo 1410 yo+14]);
for j = 1:nb
    k = secOK(j); s = sprintf('_S%d', k); yj = y(j);
    add_block('simulink/Sources/In1', B(['I' s]), 'Position', [20 yj 50 yj+14]);
    % one-cycle trailing mean of i^2:  m[n] = m[n-1] + (x[n] - x[n-N]) / N
    add_block('simulink/Math Operations/Math Function', B(['sq' s]), 'Operator', 'square', 'Position', [90 yj-5 130 yj+20]);
    add_block('simulink/Discrete/Delay', B(['dly' s]), 'DelayLength', num2str(nWin), ...
        'InitialCondition', '0', 'SampleTime', T, 'Position', [160 yj+40 200 yj+70]);
    add_block('simulink/Math Operations/Sum', B(['acc' s]), 'Inputs', '+-+', 'Position', [240 yj-5 260 yj+45]);
    add_block('simulink/Discrete/Unit Delay', B(['zacc' s]), 'InitialCondition', '0', ...
        'SampleTime', T, 'Position', [240 yj+70 270 yj+100], 'BlockMirror', 'on');
    add_block('simulink/Math Operations/Gain', B(['div' s]), 'Gain', sprintf('1/%d', nWin), 'Position', [300 yj 340 yj+30]);
    add_block('simulink/Discontinuities/Saturation', B(['pos' s]), 'UpperLimit', 'inf', 'LowerLimit', '0', 'Position', [370 yj 400 yj+30]);
    add_block('simulink/Math Operations/Sqrt', B(['rms' s]), 'Position', [430 yj 460 yj+30]);
    add_block('simulink/Math Operations/MinMax', B(['max' s]), 'Function', 'max', 'Inputs', '1', 'Position', [490 yj 520 yj+30]);
    % pickup and persistence counter: c[n] = pickup[n] * (c[n-1] + 1)
    add_block('simulink/Logic and Bit Operations/Compare To Constant', B(['pick' s]), ...
        'relop', '>=', 'const', num2str(Ipk, 17), 'Position', [560 yj 610 yj+30]);
    add_block('simulink/Signal Attributes/Data Type Conversion', B(['dbl' s]), 'OutDataTypeStr', 'double', 'Position', [640 yj 680 yj+30]);
    add_block('simulink/Sources/Constant', B(['one' s]), 'Value', '1', 'SampleTime', T, 'Position', [640 yj+50 660 yj+70]);
    add_block('simulink/Math Operations/Sum', B(['inc' s]), 'Inputs', '++', 'Position', [690 yj+45 710 yj+85]);
    add_block('simulink/Math Operations/Product', B(['cnt' s]), 'Position', [730 yj 760 yj+40]);
    add_block('simulink/Discrete/Unit Delay', B(['zcnt' s]), 'InitialCondition', '0', ...
        'SampleTime', T, 'Position', [730 yj+95 760 yj+125], 'BlockMirror', 'on');
    add_block('simulink/Logic and Bit Operations/Compare To Constant', B(['pers' s]), ...
        'relop', '>=', 'const', num2str(nPers), 'Position', [800 yj 850 yj+30]);
    % latch (stays 1 once detected) and one-sample event pulse
    add_block('simulink/Logic and Bit Operations/Logical Operator', B(['latch' s]), 'Operator', 'OR', 'Position', [880 yj 910 yj+40]);
    add_block('simulink/Discrete/Unit Delay', B(['zlat' s]), 'InitialCondition', '0', ...
        'SampleTime', T, 'Position', [880 yj+95 910 yj+125], 'BlockMirror', 'on');
    add_block('simulink/Logic and Bit Operations/Logical Operator', B(['notprev' s]), 'Operator', 'NOT', 'Position', [940 yj+95 970 yj+125]);
    add_block('simulink/Logic and Bit Operations/Logical Operator', B(['rise' s]), 'Operator', 'AND', 'Position', [1000 yj+60 1030 yj+100]);
    add_block('simulink/Signal Attributes/Data Type Conversion', B(['latd' s]), 'OutDataTypeStr', 'double', 'Position', [950 yj 990 yj+30]);
    add_block('simulink/Math Operations/Gain', B(['code' s]), 'Gain', num2str(k), 'Position', [1020 yj 1060 yj+30]);
    add_block('simulink/Sinks/Out1', B(['event' s]), 'Position', [1300 yj+70 1330 yj+84]);

    L = @(a, b) add_line(det, a, b, 'autorouting', 'on');
    L(['I' s '/1'], ['sq' s '/1']);
    L(['sq' s '/1'], ['dly' s '/1']);
    L(['sq' s '/1'], ['acc' s '/1']);
    L(['dly' s '/1'], ['acc' s '/2']);
    L(['zacc' s '/1'], ['acc' s '/3']);
    L(['acc' s '/1'], ['zacc' s '/1']);
    L(['acc' s '/1'], ['div' s '/1']);
    L(['div' s '/1'], ['pos' s '/1']);
    L(['pos' s '/1'], ['rms' s '/1']);
    L(['rms' s '/1'], ['max' s '/1']);
    L(['max' s '/1'], ['pick' s '/1']);
    L(['pick' s '/1'], ['dbl' s '/1']);
    L(['dbl' s '/1'], ['cnt' s '/1']);
    L(['zcnt' s '/1'], ['inc' s '/1']);
    L(['one' s '/1'], ['inc' s '/2']);
    L(['inc' s '/1'], ['cnt' s '/2']);
    L(['cnt' s '/1'], ['zcnt' s '/1']);
    L(['cnt' s '/1'], ['pers' s '/1']);
    L(['pers' s '/1'], ['latch' s '/1']);
    L(['zlat' s '/1'], ['latch' s '/2']);
    L(['latch' s '/1'], ['zlat' s '/1']);
    L(['zlat' s '/1'], ['notprev' s '/1']);
    L(['latch' s '/1'], ['rise' s '/1']);
    L(['notprev' s '/1'], ['rise' s '/2']);
    L(['rise' s '/1'], ['event' s '/1']);
    L(['latch' s '/1'], ['latd' s '/1']);
    L(['latd' s '/1'], ['code' s '/1']);
end
% section code: the first branch to latch is held (0 = no fault)
add_block('simulink/Signal Routing/Mux', B('Mux_code'), 'Inputs', num2str(nb), 'Position', [1100 40 1105 40+30*nb]);
add_block('simulink/Math Operations/MinMax', B('max_code'), 'Function', 'max', 'Inputs', '1', 'Position', [1130 40 1160 70]);
add_block('simulink/Signal Routing/Switch', B('hold_first'), 'Criteria', 'u2 > Threshold', 'Threshold', '0', ...
    'Position', [1190 30 1220 90]);
add_block('simulink/Discrete/Unit Delay', B('zcode'), 'InitialCondition', '0', 'SampleTime', T, ...
    'Position', [1190 110 1220 140], 'BlockMirror', 'on');
add_block('simulink/Logic and Bit Operations/Compare To Constant', B('flag_b'), 'relop', '>', 'const', '0', ...
    'Position', [1250 0 1290 25]);
add_block('simulink/Signal Attributes/Data Type Conversion', B('flag_d'), 'OutDataTypeStr', 'double', 'Position', [1310 0 1340 25]);
add_block('simulink/Signal Routing/Mux', B('Mux_rms'), 'Inputs', num2str(nb), 'Position', [1250 yo 1255 yo+30*nb]);
L = @(a, b) add_line(det, a, b, 'autorouting', 'on');
for j = 1:nb
    s = sprintf('_S%d', secOK(j));
    L(['code' s '/1'], sprintf('Mux_code/%d', j));
    L(['max' s '/1'],  sprintf('Mux_rms/%d', j));
end
L('Mux_code/1', 'max_code/1');
L('zcode/1', 'hold_first/1');
L('zcode/1', 'hold_first/2');
L('max_code/1', 'hold_first/3');
L('hold_first/1', 'zcode/1');
L('hold_first/1', 'fault_section/1');
L('hold_first/1', 'flag_b/1');
L('flag_b/1', 'flag_d/1');
L('flag_d/1', 'fault_flag/1');
L('Mux_rms/1', 'Ifault_rms/1');
end

%% ========================================================================
function s = statusText(k, p)
[~, s] = fault_section_label(k, p);
end

function toWS(mdl, name, var, pos)
add_block('simulink/Sinks/To Workspace', [mdl '/' name], 'VariableName', var, ...
    'SaveFormat', 'Structure With Time', 'MaxDataPoints', 'inf', 'SampleTime', '-1', 'Position', pos);
end

function addNote(mdl, tag, txt, xy, fs, fw, bg)
try
    a = Simulink.Annotation(mdl, txt);
catch
    try
        a = Simulink.Annotation([mdl '/' strrep(txt, '/', '//')]);
    catch ME
        fprintf('  [WARN] annotation "%s" not created (%s); Command Window and display still show the status\n', tag, ME.message);
        return;
    end
end
try
    a.Tag = tag;
catch ME
    fprintf('  [WARN] annotation tag not set (%s)\n', ME.message);
end
try, a.FontSize = fs; catch, end
try, a.FontWeight = fw; catch, end
try, a.BackgroundColor = bg; catch, end
try, a.HorizontalAlignment = 'left'; catch, end
try
    pos = a.Position;
    a.Position = [xy, xy + max([1 1], pos(3:4) - pos(1:2))];
catch
end
end

function deleteAnnotations(mdl, tags)
try
    a = find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'annotation');
catch
    return;
end
for i = 1:numel(a)
    try
        if any(strcmp(get_param(a(i), 'Tag'), tags)), delete(get_param(a(i), 'Object')); end
    catch
    end
end
end

function names = prefixed(mdl, pre)
b = find_system(mdl, 'SearchDepth', 1, 'Regexp', 'on', 'Name', ['^' pre '\d+$']);
names = cellfun(@(x) get_param(x, 'Name'), b, 'UniformOutput', false)';
if isempty(names), names = {}; end
end

function deleteBlockAndLines(blk)
if ~blockExists(blk), return; end
deletePortLines(blk);
delete_block(blk);
end

function deletePortLines(blk)
lh = get_param(blk, 'LineHandles');
f  = fieldnames(lh);
for i = 1:numel(f)
    h = lh.(f{i});
    for j = 1:numel(h)
        if h(j) ~= -1 && ishandle(h(j)), delete_line(h(j)); end
    end
end
end

function tf = connected(pa, pb)
% true if physical port pa is wired to physical port pb: each port's own
% PortConnectivity entry must list the other port's block
tf = ismember(get_param(get_param(pb, 'Parent'), 'Handle'), portNeighbours(pa)) && ...
     ismember(get_param(get_param(pa, 'Parent'), 'Handle'), portNeighbours(pb));
end

function nb = portNeighbours(port)
% handles of the blocks connected to one physical port (LConn/RConn)
nb = [];
blk = get_param(port, 'Parent');
P = get_param(blk, 'PortHandles');
i = find(P.LConn == port, 1);
if ~isempty(i), typ = sprintf('LConn%d', i);
else
    i = find(P.RConn == port, 1);
    if isempty(i), return; end
    typ = sprintf('RConn%d', i);
end
pc = get_param(blk, 'PortConnectivity');
e = pc(strcmp({pc.Type}, typ));
if isempty(e), return; end
nb = unique([e(1).DstBlock(:); e(1).SrcBlock(:)])';
nb = nb(nb ~= -1);
end

function tf = sameSet(a, b)
tf = isequal(sort(unique(a(:)))', sort(unique(b(:)))');
end

function s = names(h)
if isempty(h), s = '{}'; return; end
s = ['{' strjoin(arrayfun(@(x) get_param(x, 'Name'), h, 'UniformOutput', false), ',') '}'];
end

function h = ph(blk)
h = get_param(blk, 'PortHandles');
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
