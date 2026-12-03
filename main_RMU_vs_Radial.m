%% MAIN_RMU_VS_RADIAL
%  Design, Analysis & Simulation of Distribution System with RMU for DISCOM
%  -------------------------------------------------------------------------
%  Master script - run section by section (Ctrl+Enter) or all at once (F5).
%
%   Phase 1  Load-flow analysis           -> run_load_flow.m
%   Phase 2  Short-circuit analysis       -> run_short_circuit.m
%   Phase 3  Reliability (SAIFI, SAIDI)   -> run_reliability.m, run_monte_carlo.m
%   Phase 4  Comparative analysis + plots -> make_plots.m
%   (Simulink simulation: run_simulink_studies.m)
%
%  Requires: MATLAB R2021a or newer. Simulink + Simscape Electrical
%  (Specialized Power Systems) only for the Simulink part.

clear; clc; close all;
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
cd(here);
p = rmu_params();
resDir = fullfile(here, p.resultsDir);
if ~exist(resDir,'dir'), mkdir(resDir); end

fprintf('\n=====================================================================\n');
fprintf(' 11 kV DISCOM network : Conventional RADIAL vs RMU-based (open ring)\n');
fprintf('=====================================================================\n');
fprintf(' Grid %g kV, %g MVA SC | T1 %g MVA %g/%g kV | %d nodes, %d kVA DT total\n', ...
    p.Vhv/1e3, p.src.Ssc/1e6, p.T1.S/1e6, p.Vhv/1e3, p.Vmv/1e3, p.N, sum(p.node.DTkVA));
fprintf(' Cable: %s | Consumers: %d\n', p.cab.name, sum(p.node.cust));

%% ===================== PHASE 3 : LOAD-FLOW ANALYSIS ======================
cfgs  = {'radial','rmu_open','rmu_closed'};
lbl   = {'Radial','RMU open-ring','RMU closed-ring'};
net = cell(1,3); LF = cell(1,3);
for i = 1:3
    net{i} = build_network(p, cfgs{i});
    LF{i}  = run_load_flow(net{i}, p);
end

fprintf('\n---------------- LOAD FLOW (peak load, %s loads) ----------------\n', p.loadModel);
Vtab = table(p.node.name(:), LF{1}.Vnode_pu, LF{2}.Vnode_pu, LF{3}.Vnode_pu, ...
    LF{1}.Vlv_V, LF{2}.Vlv_V, LF{3}.Vlv_V, 'VariableNames', ...
    {'Node','V11_Radial_pu','V11_RMUopen_pu','V11_RMUclosed_pu', ...
     'VLV_Radial_V','VLV_RMUopen_V','VLV_RMUclosed_V'});
disp(Vtab);

nsMax = p.N+1;
secI = nan(nsMax,3); secL = nan(nsMax,3); secLoss = nan(nsMax,3);
for i = 1:3
    secI(LF{i}.secIdx,i)    = LF{i}.secI_A;
    secL(LF{i}.secIdx,i)    = LF{i}.secLoad_pct;
    secLoss(LF{i}.secIdx,i) = LF{i}.secLoss_kW;
end
Stab = table(compose('S%d',(1:nsMax)'), secI(:,1), secI(:,2), secI(:,3), ...
    secL(:,1), secL(:,2), secL(:,3), 'VariableNames', ...
    {'Section','I_Radial_A','I_RMUopen_A','I_RMUclosed_A', ...
     'Load_Radial_pct','Load_RMUopen_pct','Load_RMUclosed_pct'});
disp(Stab);

LFsum = table(lbl(:), cellfun(@(x) x.Pss_kW,LF)', cellfun(@(x) x.Qss_kvar,LF)', ...
    cellfun(@(x) x.Ploss_MV_kW,LF)', cellfun(@(x) x.Ploss_DT_kW,LF)', ...
    cellfun(@(x) x.Ploss_kW,LF)', cellfun(@(x) x.lossPct,LF)', ...
    cellfun(@(x) x.minVnode_pu,LF)', cellfun(@(x) x.maxVD_pct,LF)', ...
    cellfun(@(x) x.maxLoad_pct,LF)', 'VariableNames', ...
    {'Config','P_ss_kW','Q_ss_kvar','Loss11kV_kW','LossDT_kW','LossTotal_kW', ...
     'Loss_pct','MinV11_pu','MaxVD_pct','MaxSecLoad_pct'});
disp(LFsum);

% ---- N-1 check: can the RMU ring back-feed every section outage? --------
fprintf('\n---- RMU restoration (N-1) check: section out, NOP closed ----\n');
n1 = zeros(nsMax,3);
for s = 1:nsMax
    lfc = run_load_flow(build_network(p,'rmu_closed',s), p);
    n1(s,:) = [lfc.minVnode_pu, min(lfc.Vlv_V), lfc.maxLoad_pct];
end
N1tab = table(compose('S%d out',(1:nsMax)'), n1(:,1), n1(:,2), n1(:,3), ...
    'VariableNames', {'Contingency','MinV11_pu','MinVLV_V','MaxLoading_pct'});
disp(N1tab);
okN1 = all(n1(:,1) >= p.lim.Vmv_min & n1(:,3) <= 100);
fprintf(' Back-feed feasible for every section outage: %s\n', mat2str(okN1));

%% ===================== PHASE 4 : SHORT-CIRCUIT ANALYSIS ==================
SC = cell(1,3);
for i = 1:3, SC{i} = run_short_circuit(net{i}, p); end
fprintf('\n---------------- SHORT CIRCUIT (IEC 60909, c = cmax) ----------------\n');
SCtab = table(SC{1}.busName(:), SC{1}.Ik3_kA, SC{2}.Ik3_kA, SC{3}.Ik3_kA, ...
    SC{1}.Ik1_kA, SC{2}.Ik1_kA, SC{3}.Ik1_kA, SC{2}.ip_kA, SC{3}.ip_kA, ...
    'VariableNames', {'Bus','Ik3_Radial','Ik3_RMUopen','Ik3_RMUclosed', ...
    'Ik1_Radial','Ik1_RMUopen','Ik1_RMUclosed','ip_RMUopen','ip_RMUclosed'});
disp(SCtab);
%% ===================== PHASE 5 : RELIABILITY (SAIFI / SAIDI) =============
relCases = {'radial','rmu_manual'};
relLbl   = {'Radial','RMU (manual)'};
REL = cell(1,2); MC = cell(1,2);
for i = 1:2
    REL{i} = run_reliability(p, relCases{i});
    MC{i}  = run_monte_carlo(p, REL{i});
end
fprintf('\n---------------- RELIABILITY (IEEE 1366) ----------------\n');
RELtab = table(relLbl(:), cellfun(@(r) r.SAIFI,REL)', cellfun(@(r) r.SAIDI,REL)', ...
    cellfun(@(r) r.CAIDI,REL)', cellfun(@(r) r.MAIFI,REL)', cellfun(@(r) r.ASAI,REL)', ...
    cellfun(@(r) r.ENS,REL)', cellfun(@(m) m.SAIFI,MC)', cellfun(@(m) m.SAIDI,MC)', ...
    cellfun(@(m) m.SAIDI_P90,MC)', 'VariableNames', ...
    {'Case','SAIFI','SAIDI_h','CAIDI_h','MAIFI','ASAI','ENS_kWh', ...
     'SAIFI_MC','SAIDI_MC_h','SAIDI_P90_h'});
disp(RELtab);
fprintf(' SAIDI improvement RMU manual vs radial    : %5.1f %%\n', 100*(1-REL{2}.SAIDI/REL{1}.SAIDI));
fprintf(' SAIFI improvement RMU manual vs radial    : %5.1f %%\n', 100*(1-REL{2}.SAIFI/REL{1}.SAIFI));

nodeRel = table(p.node.name(:), REL{1}.node_lambda, REL{1}.node_U, ...
    REL{2}.node_lambda, REL{2}.node_U, ...
    'VariableNames', {'Node','lam_Radial','U_Radial_h','lam_RMUman','U_RMUman_h'});
disp(nodeRel);

%% ===================== PHASE 6 : COMPARATIVE ANALYSIS ====================
% Annual energy lost (MWh/yr) = peak loss x loss-load factor x 8760 h
eloss = @(lf) lf.Ploss_kW * p.LLF * 8760 / 1e3;

CMP = table( ...
  {'Min 11 kV node voltage (pu)'; 'Min LV voltage (V)'; 'Max voltage drop (%)'; ...
   'Peak losses 11kV+DT (kW)'; 'Energy loss (MWh/yr)'; 'Max section loading (%)'; ...
   'Max Ik3 at 11 kV nodes (kA)'; 'Min Ik3 at 11 kV nodes (kA)'; ...
   'SAIFI (int/cust/yr)'; 'SAIDI (h/cust/yr)'; 'ENS (MWh/yr)'}, ...
  [LF{1}.minVnode_pu; min(LF{1}.Vlv_V); LF{1}.maxVD_pct; LF{1}.Ploss_kW; eloss(LF{1}); ...
   LF{1}.maxLoad_pct; max(SC{1}.Ik3_kA(SC{1}.isNode)); min(SC{1}.Ik3_kA(SC{1}.isNode)); ...
   REL{1}.SAIFI; REL{1}.SAIDI; REL{1}.ENS/1e3], ...
  [LF{2}.minVnode_pu; min(LF{2}.Vlv_V); LF{2}.maxVD_pct; LF{2}.Ploss_kW; eloss(LF{2}); ...
   LF{2}.maxLoad_pct; max(SC{2}.Ik3_kA(SC{2}.isNode)); min(SC{2}.Ik3_kA(SC{2}.isNode)); ...
   REL{2}.SAIFI; REL{2}.SAIDI; REL{2}.ENS/1e3], ...
  'VariableNames', {'Parameter','Radial','RMU_manual'});
fprintf('\n================ COMPARATIVE SUMMARY ================\n');
disp(CMP);

make_plots(p, LF, SC, REL, MC, N1tab, resDir);

%% ===================== SAVE RESULTS =====================================
save(fullfile(resDir,'RMU_vs_Radial_results.mat'), 'p','net','LF','SC','REL','MC', ...
     'Vtab','Stab','LFsum','N1tab','SCtab','RELtab','nodeRel','CMP');
xls = fullfile(resDir,'RMU_vs_Radial_results.xlsx');
try
    writetable(CMP,   xls, 'Sheet','Comparison');
    writetable(LFsum, xls, 'Sheet','LoadFlow_Summary');
    writetable(Vtab,  xls, 'Sheet','Voltages');
    writetable(Stab,  xls, 'Sheet','Section_Loading');
    writetable(N1tab, xls, 'Sheet','N-1_Restoration');
    writetable(SCtab, xls, 'Sheet','Short_Circuit');
    writetable(RELtab,xls, 'Sheet','Reliability');
    writetable(nodeRel,xls,'Sheet','Node_Reliability');
catch ME
    warning('Excel export failed (%s) - writing CSV files instead.', ME.message);
    writetable(CMP,   fullfile(resDir,'Comparison.csv'));
    writetable(SCtab, fullfile(resDir,'Short_Circuit.csv'));
    writetable(RELtab,fullfile(resDir,'Reliability.csv'));
end
fprintf('\nResults, tables and figures saved in: %s\n', resDir);

%% ===================== PHASE 1-2 : SIMULINK (optional) ===================
if p.runSimulink
    run_simulink_studies;
end
