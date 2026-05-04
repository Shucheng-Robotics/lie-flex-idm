%RUN_BEAM_RELEASE_DEMO Minimal end-to-end flexible beam simulation.
% Run from repository root:
%   startup_flexid; run examples/run_beam_release_demo.m

startup_flexid;
result = simulate_beam_release('dt', 0.01, 'tFinal', 0.1, 'trace', false, 'verbose', true);

figure;
plot(result.T, result.q(1,:));
grid on;
xlabel('time [s]');
ylabel('q_1');
title('Released flexible pipe demo: first modal coordinate');
