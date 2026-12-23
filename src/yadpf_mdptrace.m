function dpf = yadpf_mdptrace(dpf, x0, max_horizon)
% Forward tracing of the optimal policy for a stochastic shortest path.
%
% Syntax: dpf = yadpf_mdptrace(dpf, x0, max_horizon)
%
% Inputs:
%    dpf - The solved MDP data structure (yadpf_mdpsolve)
%    x0  - Initial state vector, on the discrete state grid
%    max_horizon - Maximum number of successful moves (default: nXX)
%
% Each selected action must have exactly one distinct non-self successor
% with positive probability. Other outcomes may leave the state unchanged.
% This permits deterministic tracing of the visited states, without
% sampling the random waiting time or evaluating the system dynamics.
% For MDPs with multiple distinct non-self successors, use stochastic
% policy simulation instead.
%
% Outputs (stored in dpf):
%    x_star - Cell array of state values, including the terminal state
%    u_star - Cell array of optimal inputs, one per successful move
%    p_star - Probability of leaving each visited nonterminal state
%    t_star - Expected elapsed time at each successive state
%    state_ind_star - Linear indices of the traced states
%    n_horizon - Number of states in the traced path
%    trace_expected_time - Expected total travel time
%
% Other m-files required:
%    flexible_sub2ind.m, flexible_ind2sub.m

%------------- BEGIN CODE --------------

assert(strcmp(dpf.method, 'mdp'), ...
    'yadpf_mdptrace requires a solved MDP.');
assert(dpf.converged, 'The MDP solver must converge before tracing.');

if nargin < 3
    max_horizon = dpf.nXX;
end

validateattributes(x0, {'numeric'}, ...
    {'real','finite','vector','numel',dpf.n_states});
validateattributes(max_horizon, {'numeric'}, ...
    {'real','finite','scalar','integer','positive'});

% Locate the initial state on the discrete grid.
s_sub = cell(1, dpf.n_states);
for i = 1 : dpf.n_states
    [found, s_sub{i}] = ismember(x0(i), dpf.states{i});
    assert(found, 'Initial state must belong to the discrete state grid.');
end
s_id = double(flexible_sub2ind(dpf.nX, s_sub{:}));

% Preallocate the tracing results.
max_horizon = min(max_horizon, dpf.nXX);
path = zeros(max_horizon+1, 1);
p_star = zeros(max_horizon, 1);
u_star = cell(1, dpf.n_inputs);
for i = 1 : dpf.n_inputs
    u_star{i} = zeros(max_horizon, 1);
end

path(1) = s_id;
visited = false(1, dpf.nXX);
visited(s_id) = true;
k = 0;

fprintf('Forward tracing, please wait...\n');

while ~ismember(s_id, dpf.goal_nodes)

    assert(k < max_horizon, ...
        'Tracing did not reach a goal within max_horizon.');

    % Extract the optimal action from the existing policy.
    u_sub = cell(1, dpf.n_inputs);
    for i = 1 : dpf.n_inputs
        u_sub{i} = double(dpf.U_star_matrix{i}(s_id));
    end
    u_id = double(flexible_sub2ind(dpf.nU, u_sub{:}));

    % Retrieve possible successors from the existing transition table.
    successors = double(reshape(dpf.next_ind(u_id,s_id,:), [], 1));
    probabilities = double(reshape(dpf.prob(u_id,s_id,:), [], 1));

    % Ignore zero-probability outcomes and self-loops.
    moving = probabilities > 0 & successors ~= s_id;
    destinations = unique(successors(moving));

    assert(numel(destinations) == 1, ...
        ['Direct tracing requires exactly one distinct non-self ' ...
         'successor with positive probability at each visited state.']);

    next_id = destinations(1);
    assert(~visited(next_id), 'Cycle detected in the optimal policy.');

    % Account for the expected number of attempts (1/p).
    k = k + 1;
    p_star(k) = sum(probabilities(moving));
    for i = 1 : dpf.n_inputs
        u_star{i}(k) = dpf.inputs{i}(u_sub{i});
    end

    s_id = next_id;
    path(k+1) = s_id;
    visited(s_id) = true;
end

% Convert the traced state indices back to state-grid values.
path = path(1:k+1);
s_sub = flexible_ind2sub(dpf.nX, path);
x_star = cell(1, dpf.n_states);
for i = 1 : dpf.n_states
    x_star{i} = reshape(dpf.states{i}(s_sub{i}), [], 1);
end
for i = 1 : dpf.n_inputs
    u_star{i} = u_star{i}(1:k);
end

p_star = p_star(1:k);
t_star = [0; cumsum(dpf.T_ocp ./ p_star)];

% Store the results using the same conventions as yadpf_trace.
dpf.x_star = x_star;
dpf.u_star = u_star;
dpf.x_star_unsimulated = x_star;
dpf.u_star_unsimulated = u_star;
dpf.state_ind_star = path;
dpf.p_star = p_star;
dpf.t_star = t_star;
dpf.n_horizon = k+1;
dpf.trace_expected_time = t_star(end);

fprintf('Complete! %i moves, expected travel time: %.6f\n', ...
    k, dpf.trace_expected_time);

end
%------------- END OF CODE --------------
