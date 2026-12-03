function lf = run_load_flow(net, p, loadModel)
%RUN_LOAD_FLOW  Newton-Raphson load flow (polar form) on the per-unit network.
%   lf = run_load_flow(net, p)              uses p.loadModel ('PQ' or 'Z')
%   lf = run_load_flow(net, p, 'Z')         constant-impedance loads (used to
%                                           validate against Simulink RLC loads)
%
%   Works for radial, open-ring and closed-ring (meshed) configurations.

if nargin < 3 || isempty(loadModel), loadModel = p.loadModel; end
nb = net.nb;
on = find(net.br.status == 1);

%% Ybus (pi-model branches, line charging included)
Y = zeros(nb);
for k = on'
    f = net.br.f(k); t = net.br.t(k);
    y  = 1/(net.br.r(k) + 1j*net.br.x(k));
    ys = 1j*net.br.b(k)/2;
    Y(f,f) = Y(f,f) + y + ys;   Y(t,t) = Y(t,t) + y + ys;
    Y(f,t) = Y(f,t) - y;        Y(t,f) = Y(t,f) - y;
end

Ssp = -(net.Pd + 1j*net.Qd);          % specified injection
if strcmpi(loadModel,'Z')
    Y = Y + diag((net.Pd - 1j*net.Qd)./net.VloadNom.^2);
    Ssp(:) = 0;
end

%% Newton-Raphson
ref = net.slack;
pq  = setdiff((1:nb)', ref);
n   = numel(pq);
V   = ones(nb,1);  V(ref) = p.Vslack;
conv = false;
for it = 1:30
    I   = Y*V;
    S   = V.*conj(I);
    mis = Ssp - S;
    Fm  = [real(mis(pq)); imag(mis(pq))];
    if max(abs(Fm)) < 1e-10, conv = true; break; end
    Vn     = V./abs(V);
    dS_dVm = diag(V)*conj(Y*diag(Vn)) + conj(diag(I))*diag(Vn);
    dS_dVa = 1j*diag(V)*conj(diag(I) - Y*diag(V));
    J = [real(dS_dVa(pq,pq)) real(dS_dVm(pq,pq));
         imag(dS_dVa(pq,pq)) imag(dS_dVm(pq,pq))];
    dx = J\Fm;
    Va = angle(V); Vm = abs(V);
    Va(pq) = Va(pq) + dx(1:n);
    Vm(pq) = Vm(pq) + dx(n+1:end);
    V = Vm.*exp(1j*Va);
end
if ~conv, warning('Load flow (%s) did not converge', net.config); end

%% Branch flows
nbr = numel(net.br.f);
Sf = nan(nbr,1); St = nan(nbr,1); Iamp_f = nan(nbr,1);
for k = on'
    f = net.br.f(k); t = net.br.t(k);
    y  = 1/(net.br.r(k) + 1j*net.br.x(k));
    ys = 1j*net.br.b(k)/2;
    If = y*(V(f)-V(t)) + ys*V(f);
    It = y*(V(t)-V(f)) + ys*V(t);
    Sf(k) = V(f)*conj(If);
    St(k) = V(t)*conj(It);
    Iamp_f(k) = max(abs(If), abs(It))*net.Ibase(f);   % A on from-side voltage
end
Sloss = (Sf + St)*p.Sbase;                 % VA

%% Results
lf.config    = net.config;
lf.loadModel = loadModel;
lf.converged = conv;
lf.iter      = it;
lf.V         = V;
lf.Vpu       = abs(V);
lf.Vang      = angle(V)*180/pi;
lf.VkV_LL    = abs(V).*net.Vbase/1e3;
lf.busName   = net.busName;
lf.Vnode_pu  = abs(V(net.b.node));
lf.Vmvbus_pu = abs(V(net.b.mv));
lf.Vlv_V     = abs(V(net.b.lv)).*net.Vbase(net.b.lv);

isSec = strcmp(net.br.kind,'sec');
isDT  = strcmp(net.br.kind,'DT');
lf.secIdx      = net.br.sec(isSec);
lf.secI_A      = Iamp_f(isSec);
lf.secLoad_pct = 100*lf.secI_A./net.br.Iamp(isSec);
lf.secLoss_kW  = real(Sloss(isSec))/1e3;
lf.secP_kW     = real(Sf(isSec))*p.Sbase/1e3;
lf.secQ_kvar   = imag(Sf(isSec))*p.Sbase/1e3;
lf.DTload_pct  = 100*abs(Sf(isDT))*p.Sbase./(p.node.DTkVA(:)*1e3);
lf.DTloss_kW   = real(Sloss(isDT))/1e3;

lf.Ploss_MV_kW   = nansum_(lf.secLoss_kW);
lf.Qloss_MV_kvar = nansum_(imag(Sloss(isSec)))/1e3;
lf.Ploss_DT_kW   = sum(lf.DTloss_kW);
lf.Ploss_kW      = lf.Ploss_MV_kW + lf.Ploss_DT_kW;      % 11 kV network + DTs

iT1 = find(strcmp(net.br.kind,'T1'));
lf.Pss_kW   = -real(St(iT1))*p.Sbase/1e3;   % power delivered by the 11 kV bus
lf.Qss_kvar = -imag(St(iT1))*p.Sbase/1e3;
lf.Pload_kW = sum(net.Pd)*p.Sbase/1e3;
if strcmpi(loadModel,'Z')
    lf.Pload_kW = sum(net.Pd.*abs(V).^2./net.VloadNom.^2)*p.Sbase/1e3;
end
lf.lossPct  = 100*lf.Ploss_kW/lf.Pss_kW;
lf.minVnode_pu = min(lf.Vnode_pu);
lf.maxVD_pct   = 100*(lf.Vmvbus_pu - min(lf.Vnode_pu))/lf.Vmvbus_pu;
lf.maxLoad_pct = max(lf.secLoad_pct);
end

function s = nansum_(x)
s = sum(x(~isnan(x)));
end
