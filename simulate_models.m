function SIM = simulate_models(p)
%SIMULATE_MODELS  Prepare and simulate both ee_lib models with settings p.
%   SIM = simulate_models(p)  ->  SIM{1} Radial, SIM{2} RMU (open ring),
%   each the output of sim_post (including the measured detection, SIM{i}.det).
%
%   prepare_models_R2026b(p) is run first, so the fault section / injection
%   time / healthy case in p are what the models simulate, and the fault
%   detector is (re)installed. Used by run_simulink_studies and
%   run_fault_detection_tests.

here = fileparts(mfilename('fullpath'));
addpath(here);
prepare_models_R2026b(p);

mdls  = {p.sim.mdlRadial, p.sim.mdlRMU};
cfgLF = {'radial', 'rmu_open'};
SIM = cell(1,2);
for i = 1:2
    load_system(fullfile(here, [mdls{i} '.slx']));
    fprintf('Simulating %s ... ', mdls{i});  tic;
    out = sim(mdls{i}, 'ReturnWorkspaceOutputs', 'on');
    fprintf('%.1f s\n', toc);
    SIM{i} = sim_post(out, p, cfgLF{i});
    SIM{i}.model = mdls{i};
    SIM{i}.det.model = mdls{i};
    % the live status text in the model after the run (display only)
    % (the model stays loaded; StartFcn resets the text on every new run and
    % prepare_models_R2026b closes it without saving before patching)
    SIM{i}.det.statusTextInModel = readStatus(mdls{i});
end
end

function s = readStatus(mdl)
s = '';
try
    a = find_system(mdl, 'FindAll', 'on', 'Type', 'annotation', 'Tag', 'FaultStatusIndicator');
    if ~isempty(a), s = get_param(a(1), 'Text'); end
catch
end
end
