function rel = run_reliability(p, caseName)
%RUN_RELIABILITY  Analytical (FMEA / failure-mode-effect) reliability study.
%   rel = run_reliability(p, caseName)
%     caseName = 'radial'      conventional radial, feeder CB only
%                'rmu_manual'  open-ring with manually operated RMUs
%
%   For every component failure the sequence is modelled as:
%     1) feeder breaker feeding the faulted element trips  -> its customers lose supply
%     2) the smallest zone bounded by switching devices is isolated
%     3) after switching time tsw: CB re-closed, NOP closed (ring) -> back-feed
%     4) customers still unsupplied (inside zone / no path) wait for repair r
%   Interruptions <= 5 min are momentary (MAIFI), > 5 min sustained (SAIFI/SAIDI)
%   as per IEEE Std 1366-2022.

N = p.N;
switch lower(caseName)
    case 'radial',     isRing = false; tsw = p.rel.tsw_radial;
    case 'rmu_manual', isRing = true;  tsw = p.rel.tsw_manual;
    otherwise, error('Unknown case %s', caseName);
end
topo = rel_topology(p, isRing);
cust = p.node.cust(:);
Lavg = p.node.DTkVA(:)*p.loading*p.pf*p.LF;      % kW average load per node

%% Build event list
ev = struct('name',{},'lam',{},'r',{},'dur',{},'type',{});
% type(k): 0 unaffected, 1 restored by switching (tsw), 2 waits repair (r)

% (a) cable section failures
for s = 1:topo.ns
    lam = p.rel.lam_cable*topo.len(s);
    [d,ty] = eval_event(topo, s, [], [], tsw, p.rel.r_cable);
    ev(end+1) = mk(sprintf('Cable S%d',s), lam, p.rel.r_cable, d, ty); %#ok<AGROW>
end
% (b) node switchgear failures (RMU in ring / tee-off unit in radial)
for k = 1:N
    secAt = find(topo.from == k | topo.to == k);
    [d,ty] = eval_event(topo, secAt, k, [], tsw, p.rel.r_node);
    ev(end+1) = mk(sprintf('Node switchgear %s',p.node.name{k}), p.rel.lam_node, p.rel.r_node, d, ty); %#ok<AGROW>
end
% (c) distribution transformer failures (cleared by tee-off VCB / DO fuse)
for k = 1:N
    d = zeros(N,1); ty = zeros(N,1); d(k) = p.rel.r_DT; ty(k) = 2;
    ev(end+1) = mk(sprintf('DT %s',p.node.name{k}), p.rel.lam_DT, p.rel.r_DT, d, ty); %#ok<AGROW>
end
% (d) substation feeder breakers
for c = 1:size(topo.cb,1)
    [d,ty] = eval_event(topo, [], [], topo.cb(c,:), tsw, p.rel.r_CB);
    ev(end+1) = mk(sprintf('Feeder CB %d',c), p.rel.lam_CB, p.rel.r_CB, d, ty); %#ok<AGROW>
end

%% Indices
tm   = p.rel.t_momentary;
NT   = sum(cust);
nev  = numel(ev);
lamK = zeros(N,1); UK = zeros(N,1); momK = zeros(N,1);
for e = 1:nev
    d = ev(e).dur;
    sus = d > tm;  mom = d > 0 & d <= tm;
    lamK = lamK + ev(e).lam*sus;
    UK   = UK   + ev(e).lam*d.*sus;
    momK = momK + ev(e).lam*mom;
end
rel.case  = caseName;
rel.tsw_h = tsw;
rel.events = ev;
rel.node_lambda = lamK;              % sustained interruptions / yr per node
rel.node_U      = UK;                % h / yr per node
rel.node_r      = UK./max(lamK,eps); % h per interruption
rel.SAIFI = sum(lamK.*cust)/NT;      % int / customer / yr
rel.SAIDI = sum(UK.*cust)/NT;        % h / customer / yr
rel.CAIDI = rel.SAIDI/rel.SAIFI;     % h / interruption
rel.MAIFI = sum(momK.*cust)/NT;      % momentary int / customer / yr
rel.ASAI  = 1 - rel.SAIDI/8760;
rel.ENS   = sum(Lavg.*UK);           % kWh / yr
rel.AENS  = rel.ENS/NT;              % kWh / customer / yr
rel.topo  = topo;
rel.custTotal = NT;
end

%% ======================================================================
function e = mk(name, lam, r, d, ty)
e = struct('name',name,'lam',lam,'r',r,'dur',d(:),'type',ty(:));
end

function topo = rel_topology(p, isRing)
N = p.N;
if isRing, ns = N+1; else, ns = N; end
topo.N = N; topo.ns = ns; topo.isRing = isRing;
topo.from = zeros(ns,1); topo.to = zeros(ns,1); topo.len = p.Lsec(1:ns)';
for s = 1:ns
    topo.from(s) = s-1;
    if s <= N, topo.to(s) = s; else, topo.to(s) = 0; end
end
topo.swF = false(ns,1); topo.swT = false(ns,1);
topo.closedF = true(ns,1); topo.closedT = true(ns,1);
if isRing
    topo.swF(:) = true; topo.swT(:) = true;           % RMU switches both ends
    topo.closedF(p.NOPsec) = false;                   % normally open point
    topo.cb = [1 1; ns 2];                            % [section end] 1=from 2=to
else
    topo.swF(1) = true;                               % feeder CB
    if p.rel.radial_isolators, topo.swF(:) = true; end
    topo.cb = [1 1];
end
end

function [en, fdr] = bfs(topo, closedF, closedT, remSec, remNode)
% energisation from node 0; fdr(k) = head section (feeder) supplying node k
N = topo.N;
en  = false(N+1,1); fdr = zeros(N+1,1);
en(1) = true;
conduct = closedF & closedT;
conduct(remSec) = false;
for s = 1:topo.ns
    if any(remNode == topo.from(s)) || any(remNode == topo.to(s)), conduct(s) = false; end
end
queue = 0;
while ~isempty(queue)
    n = queue(1); queue(1) = [];
    for s = find(conduct)'
        if topo.from(s) == n, m = topo.to(s);
        elseif topo.to(s) == n, m = topo.from(s);
        else, continue; end
        if ~en(m+1)
            en(m+1) = true;
            if n == 0, fdr(m+1) = s; else, fdr(m+1) = fdr(n+1); end
            queue(end+1) = m; %#ok<AGROW>
        end
    end
end
end

function [dur, type] = eval_event(topo, failSec, failNode, failCB, tsw, rrep)
N = topo.N;
dur = zeros(N,1); type = zeros(N,1);
[en0, fdr0] = bfs(topo, topo.closedF, topo.closedT, [], []);

%% 1) which feeder breaker trips
F = 0;
if ~isempty(failCB)
    F = failCB(1);
elseif ~isempty(failNode)
    F = fdr0(failNode+1);
else
    s = failSec(1);
    a = topo.from(s); b = topo.to(s);
    if topo.closedF(s) && en0(a+1), F = feeder_of(a, s, fdr0);
    elseif topo.closedT(s) && en0(b+1), F = feeder_of(b, s, fdr0);
    end
end
if F == 0, return; end                       % element was de-energised
hit = (fdr0(2:end) == F) & en0(2:end);       % customers losing supply

%% 2) isolation zone (bounded by switching devices)
zs = false(topo.ns,1); zn = false(N+1,1);
secQ = failSec(:)'; nodeQ = failNode(:)';
while ~isempty(secQ) || ~isempty(nodeQ)
    if ~isempty(secQ)
        s = secQ(1); secQ(1) = [];
        if zs(s), continue; end
        zs(s) = true;
        if ~topo.swF(s) && topo.from(s) ~= 0, nodeQ(end+1) = topo.from(s); end %#ok<AGROW>
        if ~topo.swT(s) && topo.to(s)   ~= 0, nodeQ(end+1) = topo.to(s);   end %#ok<AGROW>
    else
        n = nodeQ(1); nodeQ(1) = [];
        if zn(n+1), continue; end
        zn(n+1) = true;
        for s = 1:topo.ns
            if zs(s), continue; end
            if (topo.from(s) == n && ~topo.swF(s)) || (topo.to(s) == n && ~topo.swT(s))
                secQ(end+1) = s; %#ok<AGROW>
            end
        end
    end
end

%% 3) restoration: all healthy switches closed (CB reclosed, NOP closed)
cF = true(topo.ns,1); cT = true(topo.ns,1);
if ~isempty(failCB)                          % failed breaker stays open
    if failCB(2) == 1, cF(failCB(1)) = false; else, cT(failCB(1)) = false; end
end
remNode = find(zn) - 1;
enR = bfs(topo, cF, cT, find(zs), remNode);

%% 4) outage duration per node
for k = 1:N
    if ~hit(k), continue; end
    if enR(k+1) && ~zn(k+1)
        dur(k) = tsw;  type(k) = 1;
    else
        dur(k) = rrep; type(k) = 2;
    end
end
end

function F = feeder_of(n, s, fdr0)
if n == 0, F = s; else, F = fdr0(n+1); end
end
