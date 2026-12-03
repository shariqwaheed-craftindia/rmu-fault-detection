function ci_timing
% CI diagnostic: how long short simulations take, original vs prepared model
p = rmu_params();
b = [p.sim.mdlRadial '_backup_before_R2026b'];
load_system(b);
fprintf('original model solver: %s  step %s  stop %s\n', get_param(b,'Solver'), get_param(b,'FixedStep'), get_param(b,'StopTime'));
t = tic; try, sim(b, 'StopTime', '0.02'); fprintf('ORIGINAL radial, 0.02 s simulated in %.1f s\n', toc(t));
catch e, fprintf('ORIGINAL radial sim error after %.1f s: %s\n', toc(t), e.message); end
close_system(b, 0);
prepare_models_R2026b(p);
m = p.sim.mdlRadial; load_system(m);
fprintf('prepared model solver: %s  step %s  stop %s\n', get_param(m,'Solver'), get_param(m,'FixedStep'), get_param(m,'StopTime'));
for T = [0.02 0.12]
    t = tic;
    try
        out = sim(m, 'StopTime', num2str(T));
        fprintf('PREPARED radial, %.2f s simulated in %.1f s\n', T, toc(t));
        f = out.get('fault'); fs = out.get('faultSec');
        k = find(f.signals.values > 0, 1);
        if isempty(k), fprintf('   flag never set up to %.2f s\n', T);
        else, fprintf('   flag set at t = %.5f s, section %g\n', f.time(k), fs.signals.values(k)); end
    catch e
        fprintf('PREPARED radial sim error after %.1f s: %s\n', toc(t), e.message);
    end
end
end
