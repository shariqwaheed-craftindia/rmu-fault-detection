function net = build_network(p, config, outSec)
%BUILD_NETWORK  Per-unit bus/branch model of the 11 kV network.
%   net = build_network(p, config)          config = 'radial' | 'rmu_open' | 'rmu_closed'
%   net = build_network(p, config, outSec)  additionally takes sections outSec out
%                                            of service (used for N-1 / restoration).
%
%   Bus numbering
%     1        : grid internal EMF (slack)
%     2        : 66 kV bus
%     3        : 11 kV substation bus
%     3+k      : 11 kV node Nk  (k = 1..N)
%     3+N+k    : 0.433 kV LV bus of DT at Nk

if nargin < 3, outSec = []; end
N  = p.N;
nb = 3 + 2*N;

b.src  = 1; b.hv = 2; b.mv = 3;
b.node = 3 + (1:N);
b.lv   = 3 + N + (1:N);

Vb = zeros(nb,1);
Vb([b.src b.hv]) = p.Vhv;
Vb([b.mv b.node]) = p.Vmv;
Vb(b.lv) = p.Vlv;
Zb = Vb.^2 / p.Sbase;
Ib = p.Sbase ./ (sqrt(3)*Vb);

busName = cell(nb,1);
busName{1} = 'Grid EMF'; busName{2} = '66kV Bus'; busName{3} = '11kV Bus';
for k = 1:N
    busName{b.node(k)} = sprintf('%s (11kV)', p.node.name{k});
    busName{b.lv(k)}   = sprintf('%s LV (415V)', p.node.name{k});
end

%% Loads (at LV buses)
Sdt = p.node.DTkVA(:)*1e3;
Pl  = p.loading*Sdt*p.pf;
Ql  = p.loading*Sdt*sqrt(1-p.pf^2);
Pd  = zeros(nb,1); Qd = zeros(nb,1);
Pd(b.lv) = Pl/p.Sbase;
Qd(b.lv) = Ql/p.Sbase;
VloadNom = ones(nb,1);
VloadNom(b.lv) = p.Vlv_nom/p.Vlv;       % 415 V on 433 V base

%% Branches
F = []; T = []; R = []; X = []; B = []; R0 = []; X0 = [];
kind = {}; sec = []; Iamp = []; name = {}; status = [];

    function addbr(f,t,r,x,bb,r0,x0,knd,s,ia,nm,st)
        F(end+1,1)=f; T(end+1,1)=t; R(end+1,1)=r; X(end+1,1)=x; B(end+1,1)=bb;
        R0(end+1,1)=r0; X0(end+1,1)=x0; kind{end+1,1}=knd; sec(end+1,1)=s;
        Iamp(end+1,1)=ia; name{end+1,1}=nm; status(end+1,1)=st;
    end

% grid source impedance
Zs = p.Sbase/p.src.Ssc;  rs = Zs/sqrt(1+p.src.XR^2);  xs = rs*p.src.XR;
addbr(b.src, b.hv, rs, xs, 0, rs, xs, 'src', 0, NaN, 'Grid source', 1);

% 66/11 kV transformer (Dyn11) - on system base
Zt = p.T1.Z*p.Sbase/p.T1.S;  rt = Zt/sqrt(1+p.T1.XR^2);  xt = rt*p.T1.XR;
zn = p.T1.Zn/Zb(b.mv);
addbr(b.hv, b.mv, rt, xt, 0, rt+3*zn, xt, 'T1', 0, NaN, 'T1 66/11kV', 1);

% feeder sections
switch lower(config)
    case 'radial',     nsec = N;
    case {'rmu_open','rmu_closed'}, nsec = N+1;
    otherwise, error('Unknown config "%s"', config);
end
w = 2*pi*p.f;
for s = 1:nsec
    if s == 1,          f = b.mv;        else, f = b.node(s-1); end
    if s <= N,          t = b.node(s);   else, t = b.mv;        end
    L  = p.Lsec(s);
    zB = Zb(b.mv);
    st = 1;
    if strcmpi(config,'rmu_open') && s == p.NOPsec, st = 0; end
    if any(outSec == s), st = 0; end
    addbr(f, t, p.cab.R1*L/zB, p.cab.X1*L/zB, w*p.cab.C1*L*zB, ...
          p.cab.R0*L/zB, p.cab.X0*L/zB, 'sec', s, p.cab.Iamp, sprintf('S%d',s), st);
end

% distribution transformers 11/0.433 kV (Dyn11)
for k = 1:N
    Zd = p.node.DTZ(k)*p.Sbase/(p.node.DTkVA(k)*1e3);
    rd = Zd/sqrt(1+p.node.DTXR(k)^2);  xd = rd*p.node.DTXR(k);
    ia = p.node.DTkVA(k)*1e3/(sqrt(3)*p.Vmv);
    addbr(b.node(k), b.lv(k), rd, xd, 0, rd, xd, 'DT', k, ia, ...
          sprintf('DT%d %dkVA', k, p.node.DTkVA(k)), 1);
end

%% Pack
net.config  = config;
net.nb      = nb;
net.nsec    = nsec;
net.b       = b;
net.Vbase   = Vb;
net.Zbase   = Zb;
net.Ibase   = Ib;
net.busName = busName;
net.Pd = Pd; net.Qd = Qd;
net.VloadNom = VloadNom;
net.slack   = b.src;
net.br.f = F; net.br.t = T; net.br.r = R; net.br.x = X; net.br.b = B;
net.br.r0 = R0; net.br.x0 = X0; net.br.kind = kind; net.br.sec = sec;
net.br.Iamp = Iamp; net.br.name = name; net.br.status = status;
end
