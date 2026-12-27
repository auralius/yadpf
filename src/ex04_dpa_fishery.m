%% 
% Auralius Manurung
% ME - Universitas Pertamina
% 2021
%
% Lotka-Volterra Fishery Problem
%
% Sundstrom, O., & Guzzella, L. (2009). A Generic Dynamic Programming 
% Matlab Function. 18th IEEE International Conference on Control 
% Applications, 7, 1625–1630. https://doi.org/10.1109/CCA.2009.5281131

%%
clear
close all
clc

% Initial and terminal state
x0 = 250;
xf = 750;

% Setup the states and the inputs
% The terminal penalty is steep, so the value function needs a finer grid near
% xf. Nonuniform state grids require the 'linear' solver, not 'snap'.
X = [0 : 0.1 : 700, 700 : 0.0125 : 800, 800 : 0.1 : 1000];
X = unique(round(X*1e4) / 1e4);   % remove duplicate and near-duplicate nodes
U = 0 : 1   : 10;

% Setup the horizon
Tf = 200;     % 200 days
T_ocp = 0.2;  % Every half day
t = 0 : T_ocp : Tf;

dpf.states           = {X};
dpf.inputs           = {U};
dpf.T_ocp            = T_ocp;
dpf.T_dyn            = 0.01;
dpf.n_horizon        = length(t);
dpf.state_update_fn  = @state_update_fn;
dpf.stage_cost_fn    = @stage_cost_fn;
dpf.terminal_cost_fn = @terminal_cost_fn;

% Initiate and run the solver, do forward tracing and plot the results
dpf = yadpf_solve(dpf, 'linear');
dpf = yadpf_trace(dpf, x0);
yadpf_plot(dpf, '-');

fprintf('Interpolated initial value: %.6f\n', dpf.trace_predicted_cost);
fprintf('Realized cost             : %.6f\n', dpf.trace_cost);
fprintf('Terminal population       : %.6f\n', dpf.x_star{1}(end));

% yadpf_rplot is not used here. It follows descendant_matrix, which in
% 'linear' mode is only a nearest-node proxy, not the actual trajectories.

%% The state update function
function X = state_update_fn(X, U, dt)
X{1} = X{1} + dt * (0.02 * (X{1}-X{1}.^2./ 1000) - U{1});
end

%% The stage cost function
function J = stage_cost_fn(X, U, k, dt)
J =  -dt .* U{1};
end

%% The terminal cost function
function J = terminal_cost_fn(X)
xf = 750; % Terminal state
r = 1000;
J = r * (xf-X{1}).^2;
end
