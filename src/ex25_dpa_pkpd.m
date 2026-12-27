% Example 25: Finite-horizon DP with multilinear interpolation for a
% synthetic pharmacokinetic--pharmacodynamic (PK--PD) benchmark.
%
% Dimensionless engineering model only; not a patient model, medication
% dosing recommendation, or clinical controller.
%
% Start with 21 grid points per state before increasing resolution.
clear
close all
clc

n_grid = 21;
X = linspace(0,2,n_grid);
U = 0:0.1:1;
x0 = [0 0 0 0];
T_ocp = 1;
T_dyn = T_ocp;
Tf = 40;

% Exact ZOH of the synthetic continuous-time model.
A = [-1.10 .50 .20 0; .25 -.25 0 0; .04 0 -.04 0; .70 0 0 -.70];
B = [.8;0;0;0];
M = expm([A B; zeros(1,5)]*T_dyn);
F = M(1:4,1:4);
G = M(1:4,5);

% Define the optimal control problem.
dpf.states = {X X X X};
dpf.inputs = {U};
dpf.T_ocp = T_ocp;
dpf.T_dyn = T_dyn;
dpf.n_horizon = round(Tf/T_ocp)+1;
dpf.state_update_fn = @(X,U,dt) state_update_fn(X,U,F,G);
dpf.stage_cost_fn = @(X,U,k,dt) dt*((effect_fn(X{4})-.5).^2+.01*U{1}.^2);
dpf.terminal_cost_fn = @(X) 10*(effect_fn(X{4})-.5).^2;

% Initiate and run the solver, do forward feedback tracing, plot results.
tic;
dpf = yadpf_solve(dpf,'linear');
solve_seconds = toc;
dpf = yadpf_trace(dpf,x0);
yadpf_plot(dpf,'-');

fprintf('\n--- Synthetic PK-PD interpolation benchmark ---\n');
fprintf('Solve runtime             : %.3f s\n',solve_seconds);
fprintf('Interpolated initial value: %.10g\n',dpf.trace_predicted_cost);
fprintf('Realized continuous cost  : %.10g\n',dpf.trace_cost);
fprintf('Final x3                  : %.10g\n',dpf.x_star{3}(end));
fprintf('Max state bound violation : %.3g\n',dpf.trace_max_violation);

% Plot the nonlinear output separately.
figure;
plot(dpf.t_star,effect_fn(dpf.x_star{4}),'LineWidth',2);
hold on;
plot([0 Tf],[.5 .5],'--k');
xlabel('Normalized time'); ylabel('Normalized effect');
grid on;

function X_next = state_update_fn(X,U,F,G)
X_next = cell(1,4);
for i=1:4
    X_next{i} = F(i,1).*X{1}+F(i,2).*X{2}+ ...
                F(i,3).*X{3}+F(i,4).*X{4}+G(i).*U{1};
end
end

function y = effect_fn(x)
z = x.^3;
y = z./(1+z);
end
