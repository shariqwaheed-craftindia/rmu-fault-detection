function mc = run_monte_carlo(p, rel)
%RUN_MONTE_CARLO  Sequential (year-by-year) Monte-Carlo check of SAIFI/SAIDI.
%   Uses the same failure-mode-effect table as RUN_RELIABILITY, but samples
%   failure occurrences (Poisson process) and repair times (exponential) to give
%   the year-to-year spread of the indices. No toolboxes required.

Y    = p.rel.MCyears;
rng(p.rel.seed);
cust = p.node.cust(:);
NT   = sum(cust);
tm   = p.rel.t_momentary;
N    = p.N;

CI  = zeros(Y,1);      % customer interruptions per year
CMI = zeros(Y,1);      % customer interruption hours per year
for e = 1:numel(rel.events)
    ev = rel.events(e);
    if ev.lam <= 0 || ~any(ev.type), continue; end
    % Poisson arrivals over Y years via exponential inter-arrival times
    nGuess = ceil(ev.lam*Y + 6*sqrt(ev.lam*Y) + 10);
    t = cumsum(-log(rand(nGuess,1))/ev.lam);
    while t(end) < Y
        t = [t; t(end) + cumsum(-log(rand(nGuess,1))/ev.lam)]; %#ok<AGROW>
    end
    t = t(t < Y);
    yr = floor(t) + 1;
    for j = 1:numel(t)
        rr = -ev.r*log(rand);               % sampled repair time (h)
        d  = zeros(N,1);
        d(ev.type == 1) = min(rel.tsw_h, rr);
        d(ev.type == 2) = rr;
        sus = d > tm;
        CI(yr(j))  = CI(yr(j))  + sum(cust(sus));
        CMI(yr(j)) = CMI(yr(j)) + sum(cust(sus).*d(sus));
    end
end
mc.SAIFI_y   = CI/NT;
mc.SAIDI_y   = CMI/NT;
mc.SAIFI     = mean(mc.SAIFI_y);
mc.SAIDI     = mean(mc.SAIDI_y);
mc.SAIFI_std = std(mc.SAIFI_y);
mc.SAIDI_std = std(mc.SAIDI_y);
s = sort(mc.SAIDI_y);
mc.SAIDI_P90 = s(max(1,round(0.90*Y)));
mc.years     = Y;
mc.case      = rel.case;
end
