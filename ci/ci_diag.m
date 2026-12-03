function ci_diag
% CI diagnostic: how the physical lines around Fault_S3 are stored
p = rmu_params();
for m = {p.sim.mdlRadial, p.sim.mdlRMU}
    mdl = m{1}; load_system(mdl);
    fprintf('\n===== %s =====\n', mdl);
    blks = {'Fault_S3','Cable_S3_a','Cable_S3_b','I_S1','PS2SL_I_S1'};
    H = [];
    for b = blks
        f = [mdl '/' b{1}];
        try
            ph = get_param(f, 'PortHandles');
            fprintf('%s  ref=%s\n', b{1}, get_param(f,'ReferenceBlock'));
            for fn = {'LConn','RConn','Inport','Outport'}
                hs = ph.(fn{1});
                for j = 1:numel(hs)
                    fprintf('   %s(%d) h=%.6f Line=%.6f\n', fn{1}, j, hs(j), get_param(hs(j),'Line'));
                end
            end
            pc = get_param(f, 'PortConnectivity');
            for j = 1:numel(pc)
                dst = arrayfun(@(x) get_param(x,'Name'), pc(j).DstBlock, 'UniformOutput', false);
                src = arrayfun(@(x) get_param(x,'Name'), pc(j).SrcBlock(pc(j).SrcBlock~=-1), 'UniformOutput', false);
                fprintf('   PC %s: src={%s} dst={%s}\n', pc(j).Type, strjoin(src,','), strjoin(dst,','));
            end
            H(end+1) = get_param(f,'Handle'); %#ok<AGROW>
        catch e
            fprintf('%s: %s\n', b{1}, e.message);
        end
    end
    L = find_system(mdl, 'FindAll','on','SearchDepth',1,'Type','line');
    fprintf('total lines: %d\n', numel(L));
    for l = L(:)'
        sb = get_param(l,'SrcBlockHandle'); db = get_param(l,'DstBlockHandle');
        if any(ismember([sb(:); db(:)], H))
            fprintf(' line %.6f src=%.6f(%s) dst=[%s] parent=%s children=[%s] srcblk=%s dstblk=[%s]\n', l, ...
                get_param(l,'SrcPortHandle'), '', num2str(get_param(l,'DstPortHandle')'), ...
                num2str(get_param(l,'LineParent')), num2str(get_param(l,'LineChildren')'), ...
                nm(sb), strjoin(arrayfun(@nm, db(:)', 'UniformOutput', false), ','));
        end
    end
end
end
function s = nm(h)
if h == -1, s = '-'; else, s = get_param(h,'Name'); end
end
