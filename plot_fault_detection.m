function f = plot_fault_detection(SIM, tags, p, ttl)
%PLOT_FAULT_DETECTION  Fault detection figure for a set of runs.
%   f = plot_fault_detection(SIM, tags, p, ttl)
%   For each run (column): top, measured fault-branch RMS current against the
%   pickup; bottom, the measured flag and the detected section code. Dashed
%   line = injected fault time (command), solid line = measured detection.

if nargin < 4, ttl = ''; end
n = numel(SIM);
f = figure('Name', 'Fault detection', 'Color', 'w', 'Position', [60 60 max(560, 420*n) 620]);
for i = 1:n
    s = SIM{i}; d = s.det;
    ax1 = subplot(2, n, i);
    semilogy(s.t, max(s.IfaultRms, 1e-1), 'LineWidth', 1.3); hold on; grid on;
    yline(p.det.Ipickup, 'r--', sprintf('pickup %g A', p.det.Ipickup), 'LabelHorizontalAlignment', 'left');
    marks(d);
    ylabel('I_{fault branch} (A, 1-cycle RMS)'); xlabel('Time (s)');
    title(sprintf('%s', tags{i}), 'Interpreter', 'none');
    ax2 = subplot(2, n, n + i);
    yyaxis left;  stairs(s.t, double(s.fault), 'LineWidth', 1.6); ylim([-0.1 1.2]); ylabel('measured flag');
    yyaxis right; stairs(s.t, s.faultSec, 'LineWidth', 1.2); ylim([-0.2 max([p.det.sections 1]) + 0.5]);
    ylabel('detected section k (S_k)');
    grid on; hold on; marks(d); xlabel('Time (s)');
    title(d.status, 'Interpreter', 'none');
    linkaxes([ax1 ax2], 'x');
end
if ~isempty(ttl), sgtitle(ttl, 'Interpreter', 'none'); end
end

function marks(d)
if ~isnan(d.tInjected)
    xline(d.tInjected, 'k--', 'injected', 'LabelVerticalAlignment', 'bottom');
end
if ~isnan(d.tDetect)
    xline(d.tDetect, 'm-', sprintf('detected (+%.1f ms)', d.latencyFromInjection_ms), ...
        'LabelVerticalAlignment', 'top');
end
end
