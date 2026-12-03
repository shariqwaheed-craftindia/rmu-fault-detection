function sc = run_short_circuit(net, p)
%RUN_SHORT_CIRCUIT  Symmetrical-component short-circuit study (IEC 60909 style).
%   Computes, at the 11 kV bus, every 11 kV node and every 415 V LV bus:
%     Ik3  - 3-phase initial symmetrical current      (kA)
%     Ik1  - single-line-to-ground current            (kA)
%     Ik2  - line-to-line current                     (kA)
%     ip   - peak (making) current, kappa*sqrt(2)*Ik3 (kA)
%     Sk   - 3-phase fault level                      (MVA)
%   Loads and line charging are neglected (IEC 60909). Voltage factor c = cmax.

nb = net.nb;
on = find(net.br.status == 1);
BIG = 1e8;

%% Positive-sequence Ybus (grid EMF node 1 tied to reference)
Y1 = zeros(nb);
for k = on'
    f = net.br.f(k); t = net.br.t(k);
    y = 1/(net.br.r(k) + 1j*net.br.x(k));
    Y1(f,f) = Y1(f,f) + y;  Y1(t,t) = Y1(t,t) + y;
    Y1(f,t) = Y1(f,t) - y;  Y1(t,f) = Y1(t,f) - y;
end
Y1(1,1) = Y1(1,1) + BIG;

%% Zero-sequence Ybus
%  T1 Dyn11 : delta (66 kV) blocks zero sequence; 11 kV star earthed -> shunt
%  Cable    : series Z0
%  DT Dyn11 : delta (11 kV) blocks; 415 V star earthed -> shunt at LV bus
Y0 = zeros(nb);
for k = on'
    f = net.br.f(k); t = net.br.t(k);
    y0 = 1/(net.br.r0(k) + 1j*net.br.x0(k));
    switch net.br.kind{k}
        case 'src'
            % isolated by T1 delta winding
        case 'T1'
            Y0(t,t) = Y0(t,t) + y0;
        case 'DT'
            Y0(t,t) = Y0(t,t) + y0;
        case 'sec'
            Y0(f,f) = Y0(f,f) + y0;  Y0(t,t) = Y0(t,t) + y0;
            Y0(f,t) = Y0(f,t) - y0;  Y0(t,f) = Y0(t,f) - y0;
    end
end
Y0(1,1) = Y0(1,1) + 1;  Y0(2,2) = Y0(2,2) + 1;   % dummy (isolated buses)

Z1 = inv(Y1);
Z0 = inv(Y0);

buses = [net.b.mv, net.b.node, net.b.lv];
nf = numel(buses);
Ik3 = zeros(nf,1); Ik1 = Ik3; Ik2 = Ik3; ip = Ik3; Sk = Ik3; XR = Ik3; Zth = Ik3;
for i = 1:nf
    k  = buses(i);
    z1 = Z1(k,k);  z0 = Z0(k,k);
    if net.Vbase(k) < 1000, c = p.sc.cLV; else, c = p.sc.cMV; end
    Ib = net.Ibase(k)/1e3;                         % kA
    Ik3(i) = c/abs(z1)*Ib;
    Ik1(i) = 3*c/abs(2*z1 + z0)*Ib;
    Ik2(i) = sqrt(3)*c/abs(2*z1)*Ib;
    XR(i)  = imag(z1)/real(z1);
    kappa  = 1.02 + 0.98*exp(-3/XR(i));
    ip(i)  = kappa*sqrt(2)*Ik3(i);
    Sk(i)  = sqrt(3)*net.Vbase(k)/1e3*Ik3(i);      % MVA
    Zth(i) = abs(z1)*net.Zbase(k);                 % ohm
end

sc.config  = net.config;
sc.bus     = buses(:);
sc.busName = net.busName(buses);
sc.Ik3_kA  = Ik3;  sc.Ik1_kA = Ik1;  sc.Ik2_kA = Ik2;
sc.ip_kA   = ip;   sc.Sk_MVA = Sk;   sc.XR = XR;  sc.Zth_ohm = Zth;
sc.isNode  = ismember(buses(:), net.b.node(:));
sc.isLV    = ismember(buses(:), net.b.lv(:));

sc.table = table(sc.busName(:), Ik3, Ik1, Ik2, ip, Sk, XR, ...
    'VariableNames', {'Bus','Ik3_kA','Ik1_kA','Ik2_kA','ip_kA','Sk_MVA','X_R'});
end
