%% RUN_SIMULINK_STUDIES
%  Phase 1-2 : builds (if needed) and simulates both Simulink models,
%  validates the Simulink steady state against the MATLAB load flow,
%  and plots the fault behaviour (no protection in the models).
%  Fault detection is MEASURED: each model's Fault_Detector watches the
%  current in the physical fault branch (indication only, no tripping). The
%  event summary and SimFig06 report the measured flag, the detected section
%  and the detection time next to the injected fault time.
%  For the healthy / other-time / rejection checks run run_fault_detection_tests.

p    = rmu_params();
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
addpath(here);
resDir = fullfile(here, p.resultsDir);
if ~exist(resDir,'dir'), mkdir(resDir); end

mdls  = {p.sim.mdlRadial, p.sim.mdlRMU};
cfgLF = {'radial','rmu_open'};
tags  = {'Radial','RMU (open ring)'};

% R2026b: the models are your own ee_lib models (copied into this folder);
% simulate_models runs prepare_models_R2026b (fault / stop time / fixed
% breaker states / fault detector) and then simulates both models.
% build_simulink_models is NOT used here (it needs powerlib, which R2026b
% does not ship).
SIM = simulate_models(p);

%% ---- Validation: Simulink pre-fault steady state vs MATLAB load flow ------
% Series RLC loads in Simulink are constant-impedance, so compare with a
% constant-impedance ('Z') load flow of the same configuration.
fprintf('\n===== VALIDATION : Simulink (pre-fault) vs Newton-Raphson load flow =====\n');
VAL = cell(1,2);
for i = 1:2
    lfz = run_load_flow(build_network(p, cfgLF{i}), p, 'Z');
    errV = 100*(SIM{i}.pre.Vnode_pu - lfz.Vnode_pu)./lfz.Vnode_pu;
    VAL{i} = table(p.node.name(:), lfz.Vnode_pu, SIM{i}.pre.Vnode_pu, errV, ...
        lfz.Vlv_V, SIM{i}.pre.Vlv_V, 'VariableNames', ...
        {'Node','V11_LF_pu','V11_Simulink_pu','Error_pct','VLV_LF_V','VLV_Simulink_V'});
    fprintf('\n%s   (P_bus: LF %.0f kW, Simulink %.0f kW)\n', tags{i}, lfz.Pss_kW, SIM{i}.pre.Pbus_kW);
    disp(VAL{i});
end

%% ---- Event summary ----------------------------------------------------------
if p.sim.faultEnable
    fprintf('\n===== FAULT EVENT SUMMARY (%s fault INJECTED on S%d at t = %.4f s) =====\n', ...
        p.sim.faultType, p.sim.faultSec, p.sim.tFault);
else
    fprintf('\n===== EVENT SUMMARY (healthy run: no fault injected) =====\n');
end
for i = 1:2
    s = SIM{i};
    fprintf('%-26s: head current %6.0f A rms | consumers off at end %4d of %d\n', ...
        tags{i}, s.Ifault_head_A, s.custLostAtEnd, s.custTotal);
end
fprintf(['\nMeasured fault detection (fault-branch current; pickup %g A rms, %g ms RMS window, ' ...
         'persistence %g ms, latched; indication only, no breaker is operated)\n'], ...
    p.det.Ipickup, 1e3*p.det.Twin, 1e3*p.det.Tpersist);
DET = detection_table(SIM, tags);
disp(DET);
for i = 1:2
    fprintf('%-26s: %s\n', tags{i}, SIM{i}.det.status);
end

%% ---- Figures ----------------------------------------------------------------
col = lines(p.N);
f = figure('Name','Node voltages','Color','w','Position',[60 60 1100 700]);
for i = 1:2
    subplot(2,2,i);
    plot(SIM{i}.t, SIM{i}.Vnode_pu, 'LineWidth', 1.3); grid on; ylim([-0.05 1.15]);
    xline(p.sim.tFault,'k--','Fault'); xlabel('Time (s)'); ylabel('V_{11kV} (pu, RMS)');
    title([tags{i} ' : 11 kV node voltages']); legend(p.node.name,'Location','southwest','FontSize',7);
    subplot(2,2,i+2);
    plot(SIM{i}.t, SIM{i}.Vlv_V, 'LineWidth', 1.3); grid on; ylim([-20 470]);
    xline(p.sim.tFault,'k--'); xlabel('Time (s)'); ylabel('V_{LV} (V, L-L RMS)');
    title([tags{i} ' : 415 V consumer voltages']);
end
save_png(f, resDir, 'SimFig01_Node_Voltages');

f = figure('Name','Fault current','Color','w','Position',[60 60 1100 450]);
win = SIM{1}.t > p.sim.tFault - 0.04 & SIM{1}.t < p.sim.tFault + 0.30;
for i = 1:2
    subplot(1,2,i);
    plot(SIM{i}.t(win), SIM{i}.Isec_inst(win,1:3)/1e3, 'LineWidth', 1.1); grid on;
    xlabel('Time (s)'); ylabel('i (kA)'); legend('i_a','i_b','i_c');
    title([tags{i} ' : feeder-head current (S1)']);
end
save_png(f, resDir, 'SimFig02_Fault_Current');

f = figure('Name','Service continuity','Color','w','Position',[60 60 1100 420]);
plot(SIM{1}.t, SIM{1}.custSupp, 'LineWidth', 2); hold on;
plot(SIM{2}.t, SIM{2}.custSupp, 'LineWidth', 2); grid on;
xline(p.sim.tFault,'k--','Fault'); ylim([0 1.1*SIM{1}.custTotal]);
xlabel('Time (s)'); ylabel('Consumers supplied'); legend(tags,'Location','southeast');
title('Service continuity : consumers supplied vs time');
save_png(f, resDir, 'SimFig03_Service_Continuity');

f = figure('Name','Power at 11 kV bus','Color','w','Position',[60 60 1100 420]);
for i = 1:2
    subplot(1,2,i);
    plot(SIM{i}.t, SIM{i}.Pbus_kW/1e3, SIM{i}.t, SIM{i}.Qbus_kvar/1e3, 'LineWidth', 1.3); grid on;
    xline(p.sim.tFault,'k--'); xlabel('Time (s)'); ylabel('MW / MVAr');
    legend('P','Q'); title([tags{i} ' : power from 11 kV bus']);
end
save_png(f, resDir, 'SimFig04_Bus_Power');

f = figure('Name','Section RMS currents','Color','w','Position',[60 60 1100 420]);
for i = 1:2
    subplot(1,2,i);
    semilogy(SIM{i}.t, max(SIM{i}.Isec_A,1), 'LineWidth', 1.2); grid on;
    xline(p.sim.tFault,'k--');
    xlabel('Time (s)'); ylabel('I_{rms} (A)');
    legend(compose('S%d',1:size(SIM{i}.Isec_A,2)),'Location','northeast','FontSize',7);
    title([tags{i} ' : section RMS currents']);
end
save_png(f, resDir, 'SimFig05_Section_Currents');

f = plot_fault_detection(SIM, tags, p, sprintf('Measured fault detection  (pickup %g A, persistence %g ms)', ...
    p.det.Ipickup, 1e3*p.det.Tpersist));
save_png(f, resDir, 'SimFig06_Fault_Detection');

save(fullfile(resDir,'Simulink_results.mat'), 'SIM', 'VAL', 'DET');
fprintf('\nSimulink figures and results saved in %s\n', resDir);

function save_png(f, d, name)
try, exportgraphics(f, fullfile(d,[name '.png']), 'Resolution', 200);
catch, saveas(f, fullfile(d,[name '.png'])); end
end
