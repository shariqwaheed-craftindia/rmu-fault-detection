function fault_status_indicator(mdl, action, k)
%FAULT_STATUS_INDICATOR  Live text status of the fault detector in a model.
%   Called by the model, not by the user:
%     fault_status_indicator(mdl, 'reset')        model StartFcn
%     fault_status_indicator(mdl, 'detected', k)  Assertion block of branch k,
%                                                 fired once, on the sample where
%                                                 the MEASURED flag of branch k
%                                                 latches
%   It rewrites the annotation tagged 'FaultStatusIndicator' in the model to
%   "No fault detected" or "Fault detected — Sk (..)" and prints the event with
%   the simulation time in the Command Window.
%   This is display only: it changes no block parameter and no signal.

persistent shown
if isempty(shown), shown = containers.Map('KeyType','char','ValueType','any'); end
if nargin < 3, k = 0; end

try
    p = rmu_params();
catch
    p = struct('N', 6);
end

switch lower(action)
    case 'reset'
        shown(mdl) = [];
        setText(mdl, ['FAULT DETECTOR STATUS:  ' statusOf(0, p)], [0.80 1.00 0.80]);
    case 'detected'
        prev = [];
        if isKey(shown, mdl), prev = shown(mdl); end
        if any(prev == k), return; end
        shown(mdl) = [prev k];
        t = NaN;
        try, t = get_param(mdl, 'SimulationTime'); catch, end
        secs = shown(mdl);
        txt = statusOf(secs(1), p);
        for j = 2:numel(secs)                      % only if several branches pick up
            [lab, ~] = fault_section_label(secs(j), p);
            txt = [txt ', ' lab]; %#ok<AGROW>
        end
        setText(mdl, sprintf('FAULT DETECTOR STATUS:  %s   (detected at t = %.4f s)', txt, t), ...
            [1.00 0.75 0.75]);
        fprintf('[%s] t = %.4f s : %s\n', mdl, t, statusOf(k, p));
end
end

function s = statusOf(k, p)
[~, s] = fault_section_label(k, p);
end

function setText(mdl, txt, rgb)
try
    a = find_system(mdl, 'FindAll', 'on', 'Type', 'annotation', 'Tag', 'FaultStatusIndicator');
    for i = 1:numel(a)
        set_param(a(i), 'Text', txt);
        try, set_param(a(i), 'BackgroundColor', mat2str(rgb)); catch, end
    end
catch
    % display only: never let the indicator interfere with the simulation
end
end
