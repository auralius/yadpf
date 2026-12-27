% Example 27: Synthetic two-compartment sampled PK benchmark.
% Requires the current ZOH/interpolated YADPF solver and tracer on the path.
% All quantities are dimensionless: not a patient or medication model.
clear
close all
clc

n_grid = 17;                 % 2^p+1 nodes per axis
N = 40;
grid = linspace(0,2,n_grid);
actions = 0:1/8:1;
x0 = [0 0];
T_ocp = 1;
T_dyn = T_ocp;
A = [1/2 1/8; 1/4 3/4];      % Exact discrete-time map, not expm(Ac)
G = [3/4; 0];
r = 1/64;
qf = 8;

% Every state/action pair is admissible for this nominal unit test.
assert(all(A(:)>=0) && all(G>=0) && all(2*sum(A,2)+G<=2));

dpf.states = {grid grid};
dpf.inputs = {actions};
dpf.T_ocp = T_ocp;
dpf.T_dyn = T_dyn;
dpf.n_horizon = N+1;
dpf.state_update_fn = @(X,U,dt) state_update_fn(X,U,dt,A,G);
dpf.stage_cost_fn = @(X,U,k,dt) dt.*((X{2}-1).^2+r.*U{1}.^2);
dpf.terminal_cost_fn = @(X) qf.*(X{2}-1).^2;
dpf.pk2d.A = A;
dpf.pk2d.G = G;
dpf.pk2d.r = r;
dpf.pk2d.qf = qf;

tic
dpf = yadpf_solve(dpf,'linear');
solve_seconds = toc;
dpf = yadpf_trace(dpf,x0);

fprintf('\n--- Synthetic 2D PK reference ---\n');
fprintf('DP nodes                 : %d\n',numel(grid)^2);
fprintf('Solve time (s)           : %.6f\n',solve_seconds);
fprintf('Predicted initial value  : %.12f\n',dpf.trace_predicted_cost);
fprintf('Realized objective       : %.12f\n',dpf.trace_cost);
fprintf('Max state violation      : %.12g\n',dpf.trace_max_violation);

figure('Name','Synthetic 2D PK benchmark');
t = (0:N)*T_ocp;
subplot(3,1,1)
plot(t,dpf.x_star_unsimulated{1},'LineWidth',1.5); ylabel('x_1');
ylim([0 2]); set(gca,'XGrid','on','YGrid','on')
subplot(3,1,2)
plot(t,dpf.x_star_unsimulated{2},'LineWidth',1.5); hold on
yline(1,'--'); ylabel('x_2'); ylim([0 2]); set(gca,'XGrid','on','YGrid','on')
subplot(3,1,3)
u_trace = dpf.u_star_unsimulated{1}(:);
stairs(t,[u_trace; u_trace(end)],'LineWidth',1.5); ylabel('u');
xlabel('Normalized time'); ylim([0 1.05]); set(gca,'XGrid','on','YGrid','on')

% Export only the policy value history and data needed for independent
% rational replay and outward-rounded verification. MAT v7 (not v7.3).
J_history = dpf.J_history;
save('pk2d_reference.mat','grid','actions','A','G','r','qf','x0','J_history','u_trace','-v7');

% Optional separate numerical verifier:
% cert1 = yadpf_certify_pk2d(dpf,1);
% cert2 = yadpf_certify_pk2d(dpf,2);
% cert4 = yadpf_certify_pk2d(dpf,4);
% cert8 = yadpf_certify_pk2d(dpf,8);

function X = state_update_fn(X,U,dt,A,G)
assert(dt==1,'This benchmark uses a unit sampled map.');
x1 = X{1};
x2 = X{2};
X{1} = A(1,1).*x1+A(1,2).*x2+G(1).*U{1};
X{2} = A(2,1).*x1+A(2,2).*x2+G(2).*U{1};
end
