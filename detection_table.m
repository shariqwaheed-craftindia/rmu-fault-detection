function T = detection_table(SIM, tags, caseName)
%DETECTION_TABLE  One row per run with the measured fault detection results.
%   Injected values (command to the fault block) and measured values are in
%   separate columns.
if nargin < 3, caseName = repmat({''}, 1, numel(SIM)); end
if ischar(caseName), caseName = repmat({caseName}, 1, numel(SIM)); end
n = numel(SIM);
c = cell(n, 14);
for i = 1:n
    d = SIM{i}.det;
    c(i,:) = {caseName{i}, tags{i}, d.secInjected, d.tInjected, d.tOnsetMeasured, ...
        d.detected, d.section, d.tDetect, d.latencyFromInjection_ms, d.latencyFromOnset_ms, ...
        d.peakIfaultRms_A, d.falseBeforeInjection, d.offlineMismatch_samples, d.status};
end
T = cell2table(c, 'VariableNames', {'Case','Model','InjectedSection','tInjected_s', ...
    'tOnsetMeasured_s','Detected','DetectedSection','tDetect_s','Latency_vs_injection_ms', ...
    'Latency_vs_onset_ms','PeakIfaultRms_A','FalseBeforeInjection','OfflineMismatch_samples','Status'});
end
