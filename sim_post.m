function r = sim_post(out, p, cfg)
%SIM_POST  Post-process a Simulink run (Radial or RMU model).
%   r = sim_post(out, p, 'radial' | 'rmu_open')
%   Converts the logged instantaneous signals into one-cycle RMS values,
%   active/reactive power, switch states and customers supplied vs time.
%
%   Fault detection (r.det) comes only from MEASURED signals logged by the
%   model's Fault_Detector: fault (flag), faultSec (section code), Ifault
%   (fault-branch currents) and IfaultRms. The injection time p.sim.tFault is
%   kept separately as r.det.tInjected and is never used to set the flag.

Nc   = round(1/(p.f*p.sim.Ts));                         % samples per cycle
rmsw = @(x) sqrt(movmean(x.^2, [Nc-1 0], 1));           % trailing 1-cycle RMS
N    = p.N;
get_ = @(n) out.get(n);

Vn = get_('Vnode');  t = Vn.time;  r.t = t;  r.cfg = cfg;
nt = numel(t);
% every logged signal is reshaped to [samples x channels]; a clear error is
% raised if the logged sample count or channel count is not what we expect
Vb = tn(get_('Vbus').signals.values,  nt, 3,   'Vbus');
Ib = tn(get_('Ibus').signals.values,  nt, 3,   'Ibus');
Is = tn(get_('Isec').signals.values,  nt, 0,   'Isec');
In = tn(get_('Inode').signals.values, nt, 3*N, 'Inode');
Vl = tn(get_('Vlv').signals.values,   nt, 3*N, 'Vlv');
Il = tn(get_('Ilv').signals.values,   nt, 3*N, 'Ilv');
Vn_ = tn(Vn.signals.values,           nt, 3*N, 'Vnode');
r.Isec_inst = Is;

% ---- measured fault detection (logged by Fault_Detector in the model) -------
need = {'fault','faultSec','Ifault','IfaultRms'};
have = out.who;
if ~all(ismember(need, have))
    error('sim_post:detector', ...
        ['The run has no fault-detector logs (%s missing). Run prepare_models_R2026b ' ...
         'first: it installs the detector in both models.'], strjoin(setdiff(need, have), ', '));
end
r.fault     = onT(get_('fault'),     t, 'fault')     > 0.5;   % measured flag
r.faultSec  = onT(get_('faultSec'),  t, 'faultSec');          % detected section code
r.Ifault    = onT(get_('Ifault'),    t, 'Ifault');            % fault-branch currents (A)
r.IfaultRms = onT(get_('IfaultRms'), t, 'IfaultRms');         % max-phase 1-cycle RMS (A)
r.det = detectionSummary(r, p, t);

VnR = rmsw(Vn_);  VlR = rmsw(Vl);  IsR = rmsw(Is);  InR = rmsw(In);
ns  = size(Is,2)/3;
r.Vnode_pu = zeros(numel(t),N);  r.VnodeMin_pu = r.Vnode_pu;  r.Vlv_V = r.Vnode_pu;
r.Inode_A  = r.Vnode_pu;         r.Pload_kW = r.Vnode_pu;
for k = 1:N
    c = 3*k-2:3*k;
    r.Vnode_pu(:,k)    = mean(VnR(:,c),2)*sqrt(3)/p.Vmv;
    r.VnodeMin_pu(:,k) = min(VnR(:,c),[],2)*sqrt(3)/p.Vmv;
    r.Vlv_V(:,k)       = mean(VlR(:,c),2)*sqrt(3);
    r.Inode_A(:,k)     = max(InR(:,c),[],2);
    r.Pload_kW(:,k)    = movmean(sum(Vl(:,c).*Il(:,c),2), [Nc-1 0])/1e3;
end
r.Isec_A = zeros(numel(t),ns);
for s = 1:ns, r.Isec_A(:,s) = max(IsR(:,3*s-2:3*s),[],2); end

% 11 kV bus P, Q (instantaneous power theory, averaged over a cycle)
pins = sum(Vb.*Ib,2);
qins = ((Vb(:,2)-Vb(:,3)).*Ib(:,1) + (Vb(:,3)-Vb(:,1)).*Ib(:,2) + (Vb(:,1)-Vb(:,2)).*Ib(:,3))/sqrt(3);
r.Pbus_kW   = movmean(pins, [Nc-1 0])/1e3;
r.Qbus_kvar = movmean(qins, [Nc-1 0])/1e3;
r.Ibus_A    = max(rmsw(Ib),[],2);

% customers supplied
r.energised  = r.Vnode_pu > 0.5;
r.custSupp   = r.energised*p.node.cust(:);
r.custTotal  = sum(p.node.cust);

% key instants
iPre  = find(t <= p.sim.tFault - 0.005, 1, 'last');
r.pre.Vnode_pu = r.Vnode_pu(iPre,:)';
r.pre.Vlv_V    = r.Vlv_V(iPre,:)';
r.pre.Isec_A   = r.Isec_A(iPre,:)';
r.pre.Pbus_kW  = r.Pbus_kW(iPre);
r.pre.Qbus_kvar= r.Qbus_kvar(iPre);
r.end.Vnode_pu = r.Vnode_pu(end,:)';
r.end.Vlv_V    = r.Vlv_V(end,:)';
r.end.Isec_A   = r.Isec_A(end,:)';
r.Ifault_head_A = max(r.Isec_A(t > p.sim.tFault & t < p.sim.tFault + 0.06, 1));

r.custLostAtEnd = r.custTotal - r.custSupp(end);
end

function X = tn(x, nt, nc, name)
%TN  Reshape a logged signal to [nt x nc]. nc = 0 means "any number of channels".
sz = size(x);
x = squeeze(x);
if size(x,1) ~= nt && size(x,2) == nt
    x = x.';                       % logged as [channels x samples]
end
if size(x,1) ~= nt
    error('sim_post:shape', ...
        'logged signal "%s" has size %s; expected %d samples. Check the To Workspace block.', ...
        name, mat2str(sz), nt);
end
X = reshape(x, nt, []);
if nc > 0 && size(X,2) ~= nc
    error('sim_post:shape', ...
        'logged signal "%s" has size %s; expected %d samples x %d channels.', ...
        name, mat2str(sz), nt, nc);
end
end

function X = onT(sig, t, name)
%ONT  Logged signal as [numel(t) x channels]; held (zero-order) onto t if the
%     logger ran at another rate.
x  = squeeze(sig.signals.values);
ts = sig.time(:);
if size(x,1) ~= numel(ts) && size(x,2) == numel(ts), x = x.'; end
if size(x,1) ~= numel(ts)
    error('sim_post:shape', 'logged signal "%s" has %d samples but %d time points.', ...
        name, size(x,1), numel(ts));
end
x = reshape(double(x), numel(ts), []);
if numel(ts) == numel(t) && max(abs(ts - t(:))) < 1e-12
    X = x;
else
    X = interp1(ts, x, t(:), 'previous', 'extrap');
end
end

function d = detectionSummary(r, p, t)
%DETECTIONSUMMARY  Times, section and latency of the measured detection.
d.Ipickup_A   = p.det.Ipickup;
d.Twin_s      = p.det.Twin;
d.Tpersist_s  = p.det.Tpersist;
d.sections    = p.det.sections;
% injected (commanded) fault: kept apart from everything measured
d.injected    = p.sim.faultEnable;
d.secInjected = ifelse(p.sim.faultEnable, p.sim.faultSec, 0);
d.tInjected   = ifelse(p.sim.faultEnable, p.sim.tFault, NaN);
% measured onset: first sample the fault-branch current leaves the leakage level
iOn = find(max(abs(r.Ifault), [], 2) > p.det.Ionset, 1, 'first');
d.tOnsetMeasured = ifelse(isempty(iOn), NaN, t(iOn));
% detection, from the logged flag
iD = find(r.fault, 1, 'first');
d.detected = ~isempty(iD);
if d.detected
    d.tDetect = t(iD);
    d.section = r.faultSec(find(r.faultSec > 0, 1, 'first'));
else
    d.tDetect = NaN;
    d.section = 0;
end
[d.label, d.status] = fault_section_label(d.section, p);
d.latencyFromInjection_ms = 1e3*(d.tDetect - d.tInjected);
d.latencyFromOnset_ms     = 1e3*(d.tDetect - d.tOnsetMeasured);
d.peakIfaultRms_A = max(r.IfaultRms(:));
d.falseBeforeInjection = any(r.fault & (t(:) < ifelse(isnan(d.tInjected), inf, d.tInjected)));
% independent re-computation of the same rule from the logged fault-branch
% current: checks the Simulink logic against this MATLAB reference
d.tDetectOffline = offlineDetect(r.Ifault, t, p);
d.offlineMismatch_samples = round(abs(d.tDetect - d.tDetectOffline)/p.sim.Ts);
if isnan(d.tDetect) && isnan(d.tDetectOffline), d.offlineMismatch_samples = 0; end
end

function tDet = offlineDetect(I, t, p)
N = round(p.det.Twin/p.sim.Ts);  M = round(p.det.Tpersist/p.sim.Ts);
nb = size(I,2)/3;  tDet = NaN;
for b = 1:nb
    x  = I(:, 3*b-2:3*b).^2;
    c  = cumsum([zeros(1,3); x], 1);
    ms = (c(2:end,:) - c([zeros(N,1); (1:size(x,1)-N)'] + 1, :)) / N;   % trailing mean, zero-padded start
    pk = max(sqrt(max(ms,0)), [], 2) >= p.det.Ipickup;
    run = 0;
    for i = 1:numel(pk)
        if pk(i), run = run + 1; else, run = 0; end
        if run >= M
            tDet = min(tDet, t(i), 'omitnan');
            break;
        end
    end
end
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
