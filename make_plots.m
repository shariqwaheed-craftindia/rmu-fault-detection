function make_plots(p, LF, SC, REL, MC, N1tab, resDir)
%MAKE_PLOTS  Comparative figures for the report (saved as PNG in resDir).

col = [0.80 0.33 0.10; 0.00 0.45 0.74; 0.47 0.67 0.19];   % radial / RMU / RMU2
N   = p.N;
nodes = categorical(p.node.name); nodes = reordercats(nodes, p.node.name);

%% Fig 1 - 11 kV voltage profile
f = figure('Name','Voltage profile','Color','w','Position',[80 80 900 420]);
x = 0:N;
plot(x, [LF{1}.Vmvbus_pu; LF{1}.Vnode_pu], '-o','Color',col(1,:),'LineWidth',1.8); hold on;
plot(x, [LF{2}.Vmvbus_pu; LF{2}.Vnode_pu], '-s','Color',col(2,:),'LineWidth',1.8);
plot(x, [LF{3}.Vmvbus_pu; LF{3}.Vnode_pu], '--d','Color',col(3,:),'LineWidth',1.5);
yline(p.lim.Vmv_min,'r:','Lower limit','LineWidth',1.2);
set(gca,'XTick',x,'XTickLabel',[{'11kV Bus'}, p.node.name]); grid on;
ylabel('Voltage (pu)'); title('11 kV node voltage profile at peak load');
legend('Radial','RMU open-ring','RMU closed-ring','Location','southwest');
save_fig(f, resDir, 'Fig01_Voltage_Profile_11kV');

%% Fig 2 - LV voltage at consumers
f = figure('Name','LV voltage','Color','w','Position',[80 80 900 420]);
bar(nodes, [LF{1}.Vlv_V LF{2}.Vlv_V LF{3}.Vlv_V]); hold on;
yline(p.lim.Vlv_min,'r--','415 V -6%'); yline(p.Vlv_nom,'k:','415 V');
ylim([370 445]); grid on; ylabel('LV phase-phase voltage (V)');
title('DT secondary (415 V) voltage at peak load');
legend('Radial','RMU open-ring','RMU closed-ring','Location','southoutside','Orientation','horizontal');
save_fig(f, resDir, 'Fig02_LV_Voltage');

%% Fig 3 - Section loading
f = figure('Name','Section loading','Color','w','Position',[80 80 900 420]);
L = nan(N+1,3);
for i = 1:3, L(LF{i}.secIdx,i) = LF{i}.secLoad_pct; end
bar(categorical(compose('S%d',1:N+1)), L); grid on;
ylabel('Loading (% of cable rating)'); title('Feeder section loading at peak');
legend('Radial','RMU open-ring','RMU closed-ring','Location','northeast');
save_fig(f, resDir, 'Fig03_Section_Loading');

%% Fig 4 - Losses
f = figure('Name','Losses','Color','w','Position',[80 80 700 420]);
Lm = [LF{1}.Ploss_MV_kW LF{1}.Ploss_DT_kW; LF{2}.Ploss_MV_kW LF{2}.Ploss_DT_kW; ...
      LF{3}.Ploss_MV_kW LF{3}.Ploss_DT_kW];
bar(categorical({'Radial','RMU open','RMU closed'}), Lm, 'stacked'); grid on;
ylabel('Peak active power loss (kW)'); legend('11 kV cable','DT copper','Location','northeast');
title('System losses at peak load');
save_fig(f, resDir, 'Fig04_Losses');

%% Fig 5 - Fault currents at 11 kV nodes
f = figure('Name','Short circuit','Color','w','Position',[80 80 1000 420]);
subplot(1,2,1);
bar(nodes, [SC{1}.Ik3_kA(SC{1}.isNode) SC{2}.Ik3_kA(SC{2}.isNode) SC{3}.Ik3_kA(SC{3}.isNode)]);
grid on; ylabel('I_{k3}'''' (kA)'); title('3-phase fault current, 11 kV nodes');
legend('Radial','RMU open','RMU closed','Location','southoutside','Orientation','horizontal');
subplot(1,2,2);
bar(nodes, [SC{1}.Ik1_kA(SC{1}.isNode) SC{2}.Ik1_kA(SC{2}.isNode) SC{3}.Ik1_kA(SC{3}.isNode)]);
grid on; ylabel('I_{k1}'''' (kA)'); title('Single line-to-ground fault, 11 kV nodes');
legend('Radial','RMU open','RMU closed','Location','southoutside','Orientation','horizontal');
save_fig(f, resDir, 'Fig05_Fault_Currents');

%% Fig 6 - SAIFI / SAIDI
f = figure('Name','Reliability','Color','w','Position',[80 80 1000 420]);
cats = categorical({'Radial','RMU (manual)'});
cats = reordercats(cats, {'Radial','RMU (manual)'});
subplot(1,3,1); b = bar(cats, cellfun(@(r) r.SAIFI, REL)); b.FaceColor = 'flat'; b.CData = col(1:2,:);
grid on; ylabel('int./customer/yr'); title('SAIFI');
subplot(1,3,2); b = bar(cats, cellfun(@(r) r.SAIDI, REL)); b.FaceColor = 'flat'; b.CData = col(1:2,:);
grid on; ylabel('hours/customer/yr'); title('SAIDI');
subplot(1,3,3); b = bar(cats, cellfun(@(r) r.ENS, REL)/1e3); b.FaceColor = 'flat'; b.CData = col(1:2,:);
grid on; ylabel('MWh/yr'); title('Energy not supplied');
save_fig(f, resDir, 'Fig06_SAIFI_SAIDI');

%% Fig 7 - Node unavailability
f = figure('Name','Node unavailability','Color','w','Position',[80 80 900 420]);
bar(nodes, [REL{1}.node_U REL{2}.node_U]); grid on;
ylabel('Unavailability U (h/yr)'); title('Load-point annual outage duration');
legend('Radial','RMU (manual)','Location','northwest');
save_fig(f, resDir, 'Fig07_Node_Unavailability');

%% Fig 8 - Monte-Carlo SAIDI distribution
f = figure('Name','Monte Carlo','Color','w','Position',[80 80 900 420]);
edges = 0:0.25:max(cellfun(@(m) prctile_(m.SAIDI_y,99.5), MC))+0.25;
for i = 1:2
    histogram(MC{i}.SAIDI_y, edges, 'Normalization','probability', ...
        'FaceColor', col(i,:), 'FaceAlpha', 0.45); hold on;
end
grid on; xlabel('Annual SAIDI (h/customer)'); ylabel('Probability');
title(sprintf('Monte-Carlo year-to-year SAIDI (%d simulated years)', MC{1}.years));
legend('Radial','RMU (manual)');
save_fig(f, resDir, 'Fig08_MonteCarlo_SAIDI');

%% Fig 9 - N-1 restoration
f = figure('Name','N-1','Color','w','Position',[80 80 900 380]);
yyaxis left; bar(categorical(N1tab.Contingency), N1tab.MinV11_pu); ylim([0.9 1.03]);
ylabel('Min 11 kV voltage (pu)');
yyaxis right; plot(categorical(N1tab.Contingency), N1tab.MaxLoading_pct,'-o','LineWidth',1.5);
ylabel('Max section loading (%)'); grid on;
title('RMU ring: post-restoration (back-feed) operating state for each section outage');
save_fig(f, resDir, 'Fig09_N1_Restoration');
end

function v = prctile_(x, pc)
x = sort(x(:)); v = x(max(1,round(pc/100*numel(x))));
end

function save_fig(f, d, name)
try
    exportgraphics(f, fullfile(d,[name '.png']), 'Resolution', 200);
catch
    saveas(f, fullfile(d,[name '.png']));
end
end
