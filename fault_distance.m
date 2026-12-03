function res = fault_distance(t, V, I, p)
%FAULT_DISTANCE  Locate a fault from substation-end measurements only (delta impedance method).
%   res = fault_distance(t, V, I, p)
%
%   t : time vector (s), nt x 1, uniform step
%   V : bus phase-to-ground voltages (V), nt x 3  (columns a, b, c)
%   I : bus currents into the feeder (A), nt x 3  (columns a, b, c)
%   p : rmu_params() struct
%
%   Method: the fault loop impedance seen from the bus is
%       Z = (V_fault - V_prefault) / (I_fault - I_prefault)
%   Subtracting the pre-fault phasors removes the effect of load current
%   between the bus and the fault. The reactance of Z divided by the
%   cable reactance per km gives the distance from the bus.
%
%   Usage example (after the Simulink run, adapt the signal names):
%       t = out.tout;
%       V = squeeze(out.Vbus.signals.values);   % check size: nt x 3
%       I = squeeze(out.Ibus.signals.values);
%       res = fault_distance(t, V, I, rmu_params());

w = 2*pi*p.f;
T = 1/p.f;
t = t(:);

% One-cycle windows: just before the fault, and the last cycle of the run
pre  = t >= p.sim.tFault - T & t < p.sim.tFault;
post = t >= t(end) - T & t <= t(end);
if nnz(pre) < 10 || nnz(post) < 10
    error('fault_distance:window', 'Not enough samples in the pre-fault or post-fault window.');
end

% Fundamental phasor by DFT over one cycle
phasor = @(x, m) (2/nnz(m)) * sum(x(m) .* exp(-1j*w*t(m)));

% Phase a (faulted phase for ABCG; for ABCG all phases are equal)
dV = phasor(V(:,1), post) - phasor(V(:,1), pre);
dI = phasor(I(:,1), post) - phasor(I(:,1), pre);
Z  = dV / dI;

% Distance from bus: reactance / cable reactance per km
d_km = imag(Z) / p.cab.X1;

% Reference distance from the model settings (for checking)
dTrue_km = sum(p.Lsec(1:p.sim.faultSec-1)) + p.sim.faultFrac * p.Lsec(p.sim.faultSec);

res.Z       = Z;
res.d_km    = d_km;
res.dTrue_km = dTrue_km;
res.err_km  = d_km - dTrue_km;

fprintf('Loop impedance from bus : %.4f %+.4fj ohm\n', real(Z), imag(Z));
fprintf('Estimated fault distance: %.2f km\n', d_km);
fprintf('Model fault distance    : %.2f km (S%d, %.0f%% along)\n', ...
    dTrue_km, p.sim.faultSec, 100*p.sim.faultFrac);
fprintf('Error                   : %+.2f km\n', res.err_km);
end
