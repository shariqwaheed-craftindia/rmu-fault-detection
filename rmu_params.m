function p = rmu_params()
%RMU_PARAMS  Design data for "Design, Analysis & Simulation of Distribution
%            System with RMU for DISCOM" (Radial vs RMU-based 11 kV network).
%
%   All ratings / failure data are REPRESENTATIVE ASSUMPTIONS based on
%   typical Indian DISCOM practice. Change them here only - every other script
%   (load flow, short circuit, reliability, Simulink builder) reads this.
%
%   Network studied (same physical layout for both configurations):
%
%     66 kV grid --[66/11 kV, 10 MVA, Dyn11]-- 11 kV bus
%        |                                          |
%      CB_A --S1-- N1 --S2-- N2 --S3-- N3 --S4-- N4 --S5-- N5 --S6-- N6
%                                     (NOP)                          |
%      CB_B ---------------------------S7-----------------------------+
%
%   * RADIAL : S1..S6 only, single feeder breaker CB_A, no tie (S7 absent).
%   * RMU    : 3-way RMU (2 ring load-break switches + 1 tee-off VCB) at every
%              node N1..N6, ring closed back to the bus via S7 / CB_B,
%              operated as an OPEN RING with the Normally-Open Point (NOP) at
%              the N3-end of S4.
%   Each node feeds an 11/0.433 kV distribution transformer (DT) and a 415 V load.

%% ---------------- General ------------------------------------------------
p.f        = 50;          % Hz
p.Sbase    = 10e6;        % VA  system MVA base for per-unit
p.Vhv      = 66e3;        % V   grid voltage
p.Vmv      = 11e3;        % V   MV distribution voltage (DISCOM 11 kV)
p.Vlv      = 433;         % V   DT secondary (no-load)
p.Vlv_nom  = 415;         % V   LV nominal supply voltage
p.Vslack   = 1.02;        % pu  grid EMF (represents OLTC set-point)
p.loadModel = 'PQ';       % 'PQ' (constant power) or 'Z' (constant impedance)

%% ---------------- 66 kV grid source ---------------------------------------
p.src.Ssc  = 1500e6;      % VA  3-ph short-circuit level at 66 kV
p.src.XR   = 10;          %     X/R ratio

%% ---------------- Power transformer 66/11 kV ------------------------------
p.T1.S     = 10e6;        % VA
p.T1.Z     = 0.10;        % pu (own base)
p.T1.XR    = 15;
p.T1.Zn    = 0;           % ohm, 11 kV neutral earthing (0 = solid)

%% ---------------- 11 kV cable: 3C x 300 mm2 Al XLPE -----------------------
p.cab.name = '11 kV 3C x 300 mm^2 Al XLPE';
p.cab.R1   = 0.130;       % ohm/km  (AC, 90 degC)
p.cab.X1   = 0.093;       % ohm/km
p.cab.C1   = 0.37e-6;     % F/km
p.cab.R0   = 0.80;        % ohm/km  zero sequence (incl. screen return)
p.cab.X0   = 0.35;        % ohm/km
p.cab.C0   = 0.37e-6;     % F/km    (screened cable: C0 = C1)
p.cab.Iamp = 345;         % A       continuous rating (laid direct, derated)

%% ---------------- Section lengths (km) ------------------------------------
%            S1   S2   S3   S4   S5   S6   S7(ring-closing, RMU only)
p.Lsec   = [1.5  1.2  1.4  1.0  1.3  1.2  1.6];
p.NOPsec = 4;             % NOP = from-end (N3 side) of section S4

%% ---------------- Nodes / distribution transformers / consumers -----------
p.N            = 6;
p.node.name    = {'N1','N2','N3','N4','N5','N6'};
p.node.DTkVA   = [1000 630 1000 630 1000 630];   % DT rating
p.node.DTZ     = [0.050 0.045 0.050 0.045 0.050 0.045]; % pu impedance
p.node.DTXR    = [5.0 4.3 5.0 4.3 5.0 4.3];
p.node.cust    = [320 210 300 190 340 220];       % consumers per DT
p.loading      = 0.80;    % peak DT loading (fraction of rating)
p.pf           = 0.90;    % load power factor (lagging)
p.LF           = 0.60;    % annual load factor
p.LLF          = 0.3*p.LF + 0.7*p.LF^2;           % loss load factor

%% ---------------- Voltage limits (for checking) ---------------------------
p.lim.Vmv_max = 1.06; p.lim.Vmv_min = 0.94;      % pu on 11 kV
p.lim.Vlv_max = 415*1.06; p.lim.Vlv_min = 415*0.94; % V

%% ---------------- Short circuit (IEC 60909 voltage factors) ----------------
p.sc.cMV  = 1.10;
p.sc.cLV  = 1.05;

%% ---------------- Reliability data (IEEE 1366 indices) --------------------
p.rel.lam_cable = 0.06;   % failures / km / yr (cable + joints)
p.rel.r_cable   = 10;     % h   locate + repair
p.rel.lam_DT    = 0.02;   % f/yr per DT
p.rel.r_DT      = 12;     % h   replace with spare DT
p.rel.lam_node  = 0.005;  % f/yr per node switchgear (RMU / tee-off unit)
p.rel.r_node    = 6;      % h
p.rel.lam_CB    = 0.006;  % f/yr per substation feeder breaker
p.rel.r_CB      = 8;      % h
p.rel.tsw_manual = 1.0;   % h   crew travel + FPI reading + manual RMU switching
p.rel.tsw_radial = 1.0;   % h   manual isolator switching (if radial has isolators)
p.rel.t_momentary = 5/60; % h   IEEE 1366: <= 5 min is momentary
p.rel.radial_isolators = false; % conventional radial: no sectionalising
p.rel.MCyears   = 20000;  % Monte-Carlo simulated years
p.rel.seed      = 1;

%% ---------------- Simulink simulation settings ----------------------------
p.sim.mdlRadial = 'Radial_Distribution_11kV';
p.sim.mdlRMU    = 'RMU_Distribution_11kV';
p.sim.Ts        = 50e-6;  % s  powergui discrete sample time
p.sim.Tstop     = 0.70;   % s
p.sim.tFault    = 0.10;   % s  fault INJECTION time (command to the Fault_Sk block)
p.sim.faultEnable = true; % false -> healthy run: no fault is injected at all
p.sim.faultSec  = 3;      % section to fault. Must be a section that has a
                          % physical, instrumented fault branch in BOTH models
                          % (see p.det.sections). Only S3 (N2-N3) is wired.
p.sim.faultFrac = 0.5;    % position along section (from supply side)
p.sim.faultType = 'ABCG'; % 'ABCG','ABC','AG','BC','BCG'
p.sim.Rfault    = 0.01;   % ohm
p.sim.Rground   = 0.01;   % ohm

%% ---------------- Fault detection / section indication (measurement only) ---
%  A three-phase current sensor (I_Fault_Sk) is placed in series with each
%  physical fault branch Fault_Sk. The detector works only on that MEASURED
%  current: it never reads p.sim.tFault, the fault block's command, or the old
%  Fault_Status step, and it drives no breaker (indication and logging only).
%    1. one-cycle trailing RMS of each phase current (moving window Twin)
%    2. pickup when the largest phase RMS >= Ipickup
%    3. pickup must hold continuously for Tpersist -> detected (latched)
%  The section label comes from WHICH branch sensor picked up, so it follows
%  the physical fault location, not p.sim.faultSec.
%  Healthy branch current: only the fault block's parasitic leakage,
%  G_parasitic * V_phase = 1e-4 S * 6.35 kV = 0.64 A rms. A bolted fault on
%  S3 draws several kA. Ipickup = 200 A is >300x the leakage and far below
%  the bolted-fault level; faults with Rf of more than ~30 ohm would not be
%  picked up (they draw < 200 A).
p.det.sections = 3;       % sections with an instrumented fault branch (both models)
p.det.Ipickup  = 200;     % A rms   pickup on the fault-branch current
p.det.Twin     = 1/p.f;   % s       RMS window (one cycle = 20 ms)
p.det.Tpersist = 5e-3;    % s       pickup must persist this long (quarter cycle)
p.det.Ionset   = 20;      % A inst. level used only in post-processing to time
                          %         the MEASURED onset of fault-branch current

%% ---------------- Misc ------------------------------------------------------
p.runSimulink = false;    % true -> main script also builds & runs Simulink
p.resultsDir  = 'results';
end
