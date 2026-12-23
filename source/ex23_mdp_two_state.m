% Two-state stochastic shortest-path problem
% Analytical validation of yadpf_mdpsolve.
%
% State 0: initial state
% State 1: absorbing goal
% Action 1: cost 1, success probability 0.5
% Action 2: cost 2, success probability 0.9

clear
close all
clc

% Setup the states and the inputs
X = [0 1];
U = [1 2];

% Prepare the structure
dpf.states           = {X};
dpf.inputs           = {U};
dpf.T_ocp            = 1;
dpf.max_iter         = 200;
dpf.stage_cost_fn    = @stage_cost_fn;
dpf.goal_nodes       = 2; % MATLAB index of state 1

% Transition tables: rows = inputs, columns = states, pages = outcomes.
% A success leads to the goal; a failure leaves the state unchanged.
% At the goal, every action stays there at zero cost.
dpf.next_ind(:,:,1) = uint32([2 2; 2 2]);
dpf.next_ind(:,:,2) = uint32([1 2; 1 2]);

dpf.prob(:,:,1) = [0.5 1; 0.9 1];
dpf.prob(:,:,2) = [0.5 0; 0.1 0];

% Solve the MDP (no discount factor)
dpf = yadpf_mdpsolve(dpf, 1e-10);

% Analytical reference: J(A) = min(1/0.5, 2/0.9) = 2.
J_exact = [2 0];
u_star = dpf.inputs{1}(dpf.U_star_matrix{1}(1));

fprintf('\nComputed J : [%.12f %.12f]\n', dpf.J);
fprintf('Exact J    : [%.12f %.12f]\n', J_exact);
fprintf('Optimal action at initial state: %g\n', u_star);

assert(dpf.converged, 'Stochastic value iteration did not converge.');
assert(norm(dpf.J-J_exact, inf) < 1e-8, 'Incorrect value function.');
assert(u_star == 1, 'Incorrect initial-state policy.');
assert(dpf.bellman_residual < 1e-8, 'Bellman residual too large.');
fprintf('STOCHASTIC_MDP_TEST_PASS\n');

% Deterministic special case: both actions always reach the goal.
% The third dimension collapses to one outcome.
dpf_det = dpf;
dpf_det.next_ind = uint32([2 2; 2 2]);
dpf_det.prob = ones(2,2);
dpf_det = yadpf_mdpsolve(dpf_det, 1e-10);

assert(dpf_det.converged && norm(dpf_det.J-[1 0], inf) < 1e-8, ...
    'Incorrect deterministic special case.');
assert(dpf_det.U_star_matrix{1}(1) == 1, 'Incorrect deterministic policy.');
fprintf('DETERMINISTIC_LIMIT_TEST_PASS\n');

% Plot the stochastic example
figure
subplot(2,1,1)
bar(X, dpf.J)
xlabel('State')
ylabel('Optimal cost-to-go')
grid on

subplot(2,1,2)
semilogy(1:dpf.n_iter, max(dpf.delta_J, eps), 'LineWidth', 2)
xlabel('Iteration')
ylabel('Maximum change in J')
grid on

%% The stage cost function
function J = stage_cost_fn(X, U, ~, dt)
J = dt * U{1} .* (X{1} == 0);
end
