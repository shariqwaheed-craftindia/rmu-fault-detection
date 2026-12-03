function [T, pass] = run_fault_detection_tests(only)
%RUN_FAULT_DETECTION_TESTS  Validate the measurement-based fault detector in
%   both models (MATLAB R2026b + Simscape Electrical).
%
%   Cases (each simulates Radial and RMU):
%     A  healthy       : no fault injected -> no detection from startup to end
%     B  S3 ABCG 0.10 s: default case      -> "Fault detected — S3 (N2–N3)"
%     C  S3 ABCG 0.25 s: other time        -> detection moves with the fault
%     D  faultSec = 5  : unsupported       -> rejected with an error, no run
%   For every run it checks: no false detection before the injection, the
%   detected section, detection after the measured onset, latency, the
%   Simulink flag against an offline MATLAB re-computation of the same rule,
%   and that every breaker / switch is still driven by its fixed Constant.
%
%   Outputs: results/FaultDetection_tests.mat and .csv,
%            results/SimFig07a..c_Detection_*.png, PASS/FAIL lines.
%   The models are left prepared for the default case (rmu_params) at the end.
%
%   run_fault_detection_tests({'A_healthy'}) runs only the named cases
%   (A_healthy, B_S3_t0.10, C_S3_t0.25, D_faultSec5); the B-vs-C shift check
%   runs only when both B and C are run.

here = fileparts(mfilename('fullpath'));
addpath(here);
p0 = rmu_params();
resDir = fullfile(here, p0.resultsDir);
if ~exist(resDir, 'dir'), mkdir(resDir); end
tags = {'Radial', 'RMU (open ring)'};
Ts = p0.sim.Ts;

cases = struct('name', {'A_healthy', 'B_S3_t0.10', 'C_S3_t0.25'}, ...
               'enable', {false, true, true}, 'sec', {3, 3, 3}, 'tF', {0.10, 0.10, 0.25}, ...
               'fig', {'SimFig07a_Detection_Healthy', 'SimFig07b_Detection_S3_t0p10', 'SimFig07c_Detection_S3_t0p25'});
allNames = {cases.name, 'D_faultSec5'};
if nargin < 1 || isempty(only), only = allNames; end
if ischar(only), only = {only}; end
bad = setdiff(only, allNames);
if ~isempty(bad), error('run_fault_detection_tests:case', 'unknown case(s): %s', strjoin(bad, ', ')); end
cases = cases(ismember({cases.name}, only));
rows = {}; pass = true; R = struct();
for c = 1:numel(cases)
    cs = cases(c);
    p = p0; p.sim.faultEnable = cs.enable; p.sim.faultSec = cs.sec; p.sim.tFault = cs.tF;
    fprintf('\n################ CASE %s ################\n', cs.name);
    SIM = simulate_models(p);
    R.(matlab.lang.makeValidName(cs.name)) = SIM;
    rows{end+1} = detection_table(SIM, tags, cs.name); %#ok<AGROW>
    f = plot_fault_detection(SIM, tags, p, sprintf('Case %s', cs.name));
    savePng(f, resDir, cs.fig);
    for i = 1:2
        d = SIM{i}.det;
        lab = sprintf('%s / %s', cs.name, tags{i});
        pass = check(lab, 'no detection before the injected fault time', ~d.falseBeforeInjection) && pass;
        pass = check(lab, 'Simulink flag = offline re-computation (<= 1 sample)', d.offlineMismatch_samples <= 1) && pass;
        pass = check(lab, 'breakers driven only by fixed Constants', breakersFixed(SIM{i}.model, i == 2, p)) && pass;
        if ~cs.enable
            pass = check(lab, 'healthy: no fault detected (startup and normal operation)', ~d.detected && d.section == 0) && pass;
            pass = check(lab, sprintf('healthy: fault-branch RMS %.2f A < pickup/10', d.peakIfaultRms_A), ...
                d.peakIfaultRms_A < p.det.Ipickup/10) && pass;
        else
            pass = check(lab, sprintf('detected section S%d = injected S%d', d.section, cs.sec), ...
                d.detected && d.section == cs.sec) && pass;
            pass = check(lab, sprintf('measured onset %.5f s at/after injection %.5f s', d.tOnsetMeasured, d.tInjected), ...
                d.tOnsetMeasured >= d.tInjected - Ts) && pass;
            pass = check(lab, sprintf('detection %.5f s after measured onset (+%.2f ms)', d.tDetect, d.latencyFromOnset_ms), ...
                d.tDetect > d.tOnsetMeasured) && pass;
            pass = check(lab, sprintf('latency vs injection %.2f ms within [Tpersist, Tpersist + 1 cycle]', d.latencyFromInjection_ms), ...
                d.latencyFromInjection_ms >= 1e3*(p.det.Tpersist - Ts) - 1e-6 && ...
                d.latencyFromInjection_ms <= 1e3*(p.det.Tpersist + p.det.Twin)) && pass;
        end
    end
end
% detection must follow the electrical response when the injection time moves
for i = 1:2 * (isfield(R, 'B_S3_t0_10') && isfield(R, 'C_S3_t0_25'))
    dB = R.B_S3_t0_10{i}.det; dC = R.C_S3_t0_25{i}.det;
    shift = dC.tDetect - dB.tDetect;
    pass = check(sprintf('B vs C / %s', tags{i}), ...
        sprintf('detection shifted by %.4f s for a 0.15 s later injection (+-2 ms)', shift), ...
        abs(shift - 0.15) <= 2e-3) && pass;
end
% unsupported section is rejected before any model is changed
if ismember('D_faultSec5', only)
    pD = p0; pD.sim.faultSec = 5; rejected = false; msg = '';
    try
        prepare_models_R2026b(pD);
    catch ME
        rejected = strcmp(ME.identifier, 'prepare_models_R2026b:faultSec'); msg = ME.message;
    end
    pass = check('D_faultSec5', 'p.sim.faultSec = 5 rejected with prepare_models_R2026b:faultSec', rejected) && pass;
    if rejected, fprintf('       message: %s\n', strtok(msg, newline)); end
end

if isempty(rows), T = table(); else, T = vertcat(rows{:}); end
fprintf('\n===== FAULT DETECTION TEST RESULTS =====\n');
disp(T);
save(fullfile(resDir, 'FaultDetection_tests.mat'), 'T', 'R', 'pass');
try, writetable(T, fullfile(resDir, 'FaultDetection_tests.csv')); catch, end

fprintf('\nRestoring the default case in both models ...\n');
prepare_models_R2026b(p0);
if pass
    fprintf('\nALL FAULT DETECTION CHECKS PASSED\n');
else
    fprintf('\nSOME FAULT DETECTION CHECKS FAILED (see FAIL lines above)\n');
end
end

%% ------------------------------------------------------------------------
function ok = check(lab, what, ok)
fprintf('  [%s] %-28s %s\n', ifelse(ok, 'PASS', 'FAIL'), lab, what);
end

function ok = breakersFixed(mdl, isRMU, p)
% every SL2PS_* input is a Constant; 0 (closed) except the RMU NOP device
load_system(mdl);
sl = find_system(mdl, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^SL2PS_');
ok = ~isempty(sl);
nopName = sprintf('SL2PS_RMU%d_R', p.NOPsec - 1);       % NOP = N3 end of S4
for i = 1:numel(sl)
    lh = get_param(sl{i}, 'LineHandles');
    if lh.Inport(1) == -1, ok = false; continue; end
    s = get_param(lh.Inport(1), 'SrcBlockHandle');
    if s == -1 || ~strcmp(get_param(s, 'BlockType'), 'Constant'), ok = false; continue; end
    v = str2double(get_param(s, 'Value'));
    want = double(isRMU && strcmp(get_param(sl{i}, 'Name'), nopName));
    if v ~= want, ok = false; end
end
end

function savePng(f, d, name)
try, exportgraphics(f, fullfile(d, [name '.png']), 'Resolution', 200);
catch, saveas(f, fullfile(d, [name '.png'])); end
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
