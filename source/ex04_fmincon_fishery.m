% Lotka-Volterra fishery: reference nonlinear optimization using FMINCON.
% Direct transcription, with the same dynamics and time steps as YADPF ex04.
%
% Requires MATLAB Optimization Toolbox.
% The states and inputs are continuous-valued, not quantized to a grid.
%
% terminal_mode:
%   'hard' - enforce x(Tf) = xf (compare with the analytical solution)
%   'soft' - use the same terminal penalty as YADPF ex04
%
% The numerical optimizer works with normalized states and inputs.
% Plots, costs, and reported state values are in the original units.

clear
close all
clc

%% Problem setup
x0 = 250;
xf = 750;

Tf    = 200;
T_ocp = 0.2;
T_dyn = 0.01;

terminal_mode   = 'hard'; % change to 'soft' to match YADPF ex04
terminal_weight = 1000;

N = round(Tf / T_ocp);
n_sub = round(T_ocp / T_dyn);
assert(abs(N*T_ocp-Tf) < 1e-9 && ...
       abs(n_sub*T_dyn-T_ocp) < 1e-9, ...
       'Time intervals must be integer multiples.');

xscale = 1000; % population bounds: [0, 1000]
uscale = 10;   % harvest bounds: [0, 10]
Jscale = 500;  % objective scaling for numerical conditioning

assert(strcmp(terminal_mode,'hard') || strcmp(terminal_mode,'soft'), ...
    'terminal_mode must be hard or soft.');
use_soft = strcmp(terminal_mode,'soft');

t = (0:N)' * T_ocp;

%% Decision variables: z = [x/xscale; u/uscale]
% N+1 state samples and N zero-order-held control inputs.
lb = zeros(2*N+1,1);
ub = ones(2*N+1,1);

% Fixed initial population
lb(1) = x0/xscale;
ub(1) = x0/xscale;

% Fixed terminal population in the hard-constrained benchmark
if ~use_soft
    lb(N+1) = xf/xscale;
    ub(N+1) = xf/xscale;
end

%% Construct a feasible initial guess
% The analytical continuous solution grows to 500, holds it near 500,
% and then grows to the target. Use it only as an initial guess.
t_grow1 = log((500/(1000-500))/(x0/(1000-x0))) / 0.02;
t_grow2 = log((xf/(1000-xf))/(500/(1000-500))) / 0.02;
t_mid = t(1:end-1) + T_ocp/2;
harvest_mask = (t_mid >= t_grow1) & (t_mid < Tf-t_grow2);

% Adjust the nominal middle-phase harvest to meet the terminal state
% under the actual Euler integration used by the discrete model.
seed_u = fzero(@(h) seed_terminal_error(h, harvest_mask, ...
    x0/xscale, xf/xscale, uscale, T_dyn, n_sub), [4.5 5.5]);

v0 = (seed_u/uscale) * double(harvest_mask);
s0 = rollout(x0/xscale, v0, T_dyn, n_sub);
z0 = [s0; v0];

if ~use_soft
    z0(N+1) = xf/xscale; % eliminate any tiny root-finding residual
end

%% Nonlinear optimization
% Exact objective gradients and sparse constraint Jacobians avoid
% expensive finite differences for this 2001-variable problem.
objective = @(z) objective_fn(z, N, T_ocp, xscale, uscale, ...
    xf, terminal_weight, Jscale, use_soft);
constraints = @(z) dynamics_constraints(z, N, T_dyn, n_sub);

options = optimoptions('fmincon', ...
    'Algorithm', 'interior-point', ...
    'SpecifyObjectiveGradient', true, ...
    'SpecifyConstraintGradient', true, ...
    'HessianApproximation', 'lbfgs', ...
    'Display', 'iter', ...
    'MaxIterations', 500, ...
    'MaxFunctionEvaluations', 100000, ...
    'ConstraintTolerance', 1e-9, ...
    'OptimalityTolerance', 1e-7, ...
    'StepTolerance', 1e-12);

[z_opt, fval, exitflag, output] = fmincon( ...
    objective, z0, [], [], [], [], lb, ub, constraints, options);

%% Extract results and independently verify the trajectory
x = xscale * z_opt(1:N+1);
u = uscale * z_opt(N+2:end);

% Independent forward integration using the optimized inputs
x_sim = xscale * rollout(x0/xscale, u/uscale, T_dyn, n_sub);
[~, ceq] = constraints(z_opt);

harvest = T_ocp * sum(u);
terminal_error = x_sim(end) - xf;
max_dynamic_error = xscale * max(abs(ceq));
max_rollout_error = max(abs(x-x_sim));
J_analytic = 5 * (Tf-t_grow1-t_grow2);

fprintf('\n--- FMINCON fishery benchmark ---\n');
fprintf('Terminal mode            : %s\n', terminal_mode);
fprintf('Exit flag                : %d\n', exitflag);
fprintf('Iterations               : %d\n', output.iterations);
fprintf('Total harvest            : %.8f\n', harvest);
fprintf('Objective value          : %.8f\n', Jscale*fval);
fprintf('Final optimized state    : %.8f\n', x(end));
fprintf('Final simulated state    : %.8f\n', x_sim(end));
fprintf('Terminal error           : %.8g\n', terminal_error);
fprintf('Max dynamics residual    : %.8g\n', max_dynamic_error);
fprintf('Max state rollout error  : %.8g\n', max_rollout_error);
fprintf('Analytical hard-constraint harvest: %.8f\n', J_analytic);

if exitflag <= 0
    warning('FMINCON did not report successful convergence. Inspect residuals.');
end

%% Visualization
figure

subplot(2,1,1)
plot(t, x, 'LineWidth', 2)
hold on
plot(t, x_sim, '--', 'LineWidth', 1)
yline(xf, ':k')
yline(500, ':', 'Color', [0.3 0.6 0.3])
ylabel('Fish population')
legend('Optimized state', 'Independent simulation', 'Target', ...
    'Maximum-growth population', 'Location', 'best')
grid on

subplot(2,1,2)
stairs(t, [u; u(end)], 'LineWidth', 2)
yline(5, ':k')
ylim([0 10])
xlabel('Time (days)')
ylabel('Harvesting rate')
grid on

%% Objective function and exact gradient
function [J, g] = objective_fn(z, N, T_ocp, xscale, uscale, ...
    xf, terminal_weight, Jscale, use_soft)

v = z(N+2:end);
J = -T_ocp*uscale*sum(v);
g = zeros(2*N+1,1);
g(N+2:end) = -T_ocp*uscale;

if use_soft
    terminal_error = xscale*z(N+1) - xf;
    J = J + terminal_weight*terminal_error^2;
    g(N+1) = 2*terminal_weight*xscale*terminal_error;
end

J = J/Jscale;
g = g/Jscale;
end

%% Nonlinear dynamic equality constraints and sparse Jacobian
function [c, ceq, GC, GCeq] = dynamics_constraints(z, N, T_dyn, n_sub)

s = z(1:N+1);
v = z(N+2:end);

% Vectorized simulation of each control interval independently
[s_next, a, b] = plant_advance(s(1:end-1), v, T_dyn, n_sub);

% x(k+1) must agree with the simulated next state.
c = [];
ceq = s(2:end) - s_next;

if nargout > 2
    % FMINCON expects one column per constraint and one row per variable.
    k = (1:N)';
    rows = [k; k+1; N+1+k];
    cols = [k; k; k];
    vals = [-a; ones(N,1); -b];
    GC = sparse(2*N+1,0);
    GCeq = sparse(rows, cols, vals, 2*N+1, N);
end
end

%% Dynamics: s = x/1000, v = u/10
function [s, a, b] = plant_advance(s, v, T_dyn, n_sub)

% Sensitivities to the state at interval start and to the held input.
a = ones(size(s));
b = zeros(size(s));

for j = 1:n_sub
    d = 1 + T_dyn*0.02*(1-2*s);
    a = d.*a;
    b = d.*b - T_dyn*0.01;

    % Original fishery equation in normalized units.
    s = s + T_dyn*(0.02*s.*(1-s) - 0.01*v);
end
end

%% Independent sequential simulation
function s = rollout(s_initial, v, T_dyn, n_sub)

s = zeros(numel(v)+1,1);
s(1) = s_initial;

for k = 1:numel(v)
    s(k+1) = plant_advance(s(k), v(k), T_dyn, n_sub);
end
end

%% Terminal error used only to construct the initial guess
function e = seed_terminal_error(h, mask, s0, sf, uscale, T_dyn, n_sub)

v = (h/uscale)*double(mask);
s = rollout(s0, v, T_dyn, n_sub);
e = s(end)-sf;
end
