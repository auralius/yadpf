function dpf = yadpf_mdpsolve(dpf, tol)
% Solve an undiscounted stochastic shortest-path problem with value iteration.
%
% Syntax: dpf = yadpf_mdpsolve(dpf, tol)
%
% Inputs:
%   dpf.states, dpf.inputs - Cell arrays of discrete state and input grids.
%   dpf.next_ind           - Successor state indices (nUU x nXX x nW).
%   dpf.prob               - Transition probabilities, same dimensions.
%   dpf.goal_nodes         - Linear indices of absorbing goal states.
%   dpf.stage_cost_fn      - Stationary cost function (X,U,k,T_ocp).
%   dpf.T_ocp              - Duration of one decision interval.
%   dpf.max_iter           - Maximum number of value iterations.
%   tol                    - Infinity-norm stopping tolerance (default 1e-3).
%
% Outputs:
%   dpf.J, dpf.U_star_matrix, dpf.delta_J, dpf.n_iter, dpf.converged
%
% Assumptions for this first version:
%   All inputs are available at every state.
%   Non-goal state-input costs are strictly positive and finite.
%   Goal states are absorbing with zero cost.
%   A proper policy (finite expected time to a goal) should exist from every
%   state. This is a modeling requirement, not verified by this solver.
%   Even zero-probability outcomes must have valid successor indices.
%   No discount factor is required (gamma = 1).
%
% Other m-files required:
%   fastreprowvec.m, fastrepcolvec.m, flexible_ind2sub.m
%
% Author:
%   Auralius Manurung
%   auralius.manurung@ieee.org

%------------- BEGIN CODE --------------

if nargin < 2
    tol = 1e-3;
end

validateattributes(tol, {'numeric'}, ...
    {'real','finite','scalar','positive'});
validateattributes(dpf.max_iter, {'numeric'}, ...
    {'real','finite','scalar','integer','positive'});
validateattributes(dpf.T_ocp, {'numeric'}, ...
    {'real','finite','scalar','positive'});

% Calculate number of the states, the inputs and the nodes
assert(iscell(dpf.states) && ~isempty(dpf.states) && ...
       iscell(dpf.inputs) && ~isempty(dpf.inputs), ...
       'states and inputs must be nonempty cell arrays.');

n_states = numel(dpf.states);
n_inputs = numel(dpf.inputs);

nX = reshape(cellfun(@numel, dpf.states), 1, []);
nU = reshape(cellfun(@numel, dpf.inputs), 1, []);
assert(all(nX > 0) && all(nU > 0), 'Grids must not be empty.');

ub = reshape(cellfun(@max, dpf.states), 1, []);
lb = reshape(cellfun(@min, dpf.states), 1, []);
nXX = prod(nX);
nUU = prod(nU);

% User-supplied transition tables
next_ind = dpf.next_ind;
prob = dpf.prob;

assert(ndims(next_ind) <= 3 && isequal(size(next_ind), size(prob)) && ...
       size(next_ind,1) == nUU && size(next_ind,2) == nXX && ...
       size(next_ind,3) >= 1, ...
       'next_ind and prob must have dimensions nUU x nXX x nW.');

validateattributes(next_ind, {'numeric'}, ...
    {'real','finite','integer','>=',1,'<=',nXX});
validateattributes(prob, {'numeric'}, ...
    {'real','finite','>=',0,'<=',1});
prob = double(prob);

nW = size(next_ind,3);
assert(all(abs(sum(prob,3)-1) <= 1e-10, 'all'), ...
    'Transition probabilities must sum to one for every state-input pair.');

% The goal states are absorbing and have zero cost
validateattributes(dpf.goal_nodes, {'numeric'}, ...
    {'real','finite','vector','nonempty','integer','>=',1,'<=',nXX});
goal_nodes = reshape(double(unique(dpf.goal_nodes)), 1, []);
is_goal = false(1,nXX);
is_goal(goal_nodes) = true;

for w = 1:nW
    assert(all(double(next_ind(:,goal_nodes,w)) == goal_nodes | ...
               prob(:,goal_nodes,w) == 0, 'all'), ...
        'Every positive-probability transition from a goal must return to itself.');
end

fprintf('State    : %i nodes\n', nXX);
fprintf('Input    : %i nodes\n', nUU);
fprintf('Outcomes : %i branches per state-input pair\n', nW);

% Create X and U, their dimensions are nUU times nXX
fprintf('Calculating stage cost...\n');
X = generate_X_for_all_U();
U = generate_U_for_all_X();

% This is a stationary problem: k is fixed, not the iteration index.
L = dpf.stage_cost_fn(X, U, 1, dpf.T_ocp);
if isscalar(L)
    L = repmat(L, nUU, nXX);
end

assert(isequal(size(L), [nUU nXX]), ...
    'stage_cost_fn must return an nUU x nXX matrix or a scalar.');
validateattributes(L, {'numeric'}, {'real','finite'});
L = double(L);
assert(all(L(:,goal_nodes) == 0, 'all'), ...
    'Stage cost must be zero at every goal state.');
assert(all(L(:,~is_goal) > 0, 'all'), ...
    'Stage cost must be strictly positive outside the goal states.');

clear X U;

% Value iteration
fprintf('Running stochastic value iteration algorithm...\n');
fprintf('Iteration #');
ll = 0;

converged = false;
J = zeros(1, nXX);
delta_J = zeros(1, dpf.max_iter);

for k = 1:dpf.max_iter
    fprintf(repmat('\b',1,ll));
    ll = fprintf('%i',k);

    J_old = J;

    % Expected cost over all possible successor states
    Q = calculate_Q(J_old);

    % Optimal value for every state
    J = min(Q, [], 1);
    J(goal_nodes) = 0;
    clear Q;

    assert(all(isfinite(J)), 'Value iteration produced a non-finite cost.');
    delta_J(k) = norm(J-J_old, inf);

    if delta_J(k) < tol
        converged = true;
        break;
    end
end

fprintf('\nComplete!\n');

if converged
    fprintf('Converged after %i iterations with tolerance %g.\n', k, tol);
else
    warning('YADPF:MDPNotConverged', ...
        'Value iteration did not converge after %i iterations. Check the SSP model.', k);
end

% Extract the stationary policy from the final value function
Q = calculate_Q(J);
[J_min, J_min_idx] = min(Q, [], 1);
bellman_residual = norm(J_min-J, inf);
clear Q;

b = flexible_ind2sub(nU, J_min_idx);
U_star_matrix = cell(1,n_inputs);
for i = 1:n_inputs
    U_star_matrix{i} = uint32(reshape(b{i},1,nXX));
end

% Store results. There is no unique descendant_matrix in a stochastic MDP.
dpf.J             = J;
dpf.U_star_matrix = U_star_matrix;
dpf.n_iter        = k;
dpf.delta_J       = delta_J(1:k);
dpf.converged     = converged;
dpf.tol           = tol;
dpf.bellman_residual = bellman_residual;

% Additional information needed by policy lookup and simulation
dpf.n_states  = n_states;
dpf.n_inputs  = n_inputs;
dpf.nX        = nX;
dpf.nU        = nU;
dpf.lb        = lb;
dpf.ub        = ub;
dpf.nUU       = nUU;
dpf.nXX       = nXX;
dpf.nW        = nW;
dpf.goal_nodes = goal_nodes;
dpf.method    = 'mdp';

    function X = generate_X_for_all_U()
    % Generate state matrices of size nUU x nXX.
        sub = flexible_ind2sub(nX, fastreprowvec(1:nXX, nUU));
        X = cell(1,n_states);
        for n = 1:n_states
            X{n} = reshape(dpf.states{n}(sub{n}), nUU, nXX);
        end
    end

    function U = generate_U_for_all_X()
    % Generate input matrices of size nUU x nXX.
        sub = flexible_ind2sub(nU, fastrepcolvec((1:nUU)', nXX));
        U = cell(1,n_inputs);
        for n = 1:n_inputs
            U{n} = reshape(dpf.inputs{n}(sub{n}), nUU, nXX);
        end
    end

    function Q = calculate_Q(V)
    % Bellman state-input cost: L(x,u) + E[V(x')].
        Q = L;
        for w = 1:nW
            Q = Q + prob(:,:,w) .* ...
                reshape(V(next_ind(:,:,w)), nUU, nXX);
        end
        Q(:,goal_nodes) = 0;
    end

end
%------------- END OF CODE --------------
