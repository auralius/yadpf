function sim = yadpf_visim(dpf, x0, n_steps)
% YADPF_VISIM  Closed-loop simulation using the optimal VI policy.
%
%   sim = yadpf_visim(dpf, x0, n_steps)
%
% Inputs:
%   dpf     - Results returned by yadpf_visolve.
%   x0      - Initial state vector inside the state grid.
%   n_steps - Number of control intervals of duration dpf.T_ocp.
%
% Outputs:
%   sim.x   - Simulated states, including the initial and final states.
%   sim.u   - Zero-order-held inputs at the dynamic simulation rate.
%   sim.t_x - Time vector for sim.x.
%   sim.t_u - Time vector for sim.u.
%
% The policy is evaluated every T_ocp and the plant is integrated every
% T_dyn. State clipping at each control-interval endpoint matches the
% existing yadpf_visolve transition model. This clipping represents the
% chosen numerical model, not necessarily a physical plant constraint.
%
% Requires yadpf_vipolicy.m.

assert(strcmp(dpf.method, 'vi'), ...
    'yadpf_visim requires a value iteration solution.');
validateattributes(x0, {'numeric'}, ...
    {'real', 'finite', 'vector', 'numel', dpf.n_states}, ...
    mfilename, 'x0');
validateattributes(n_steps, {'numeric'}, ...
    {'real', 'finite', 'scalar', 'integer', 'positive'}, ...
    mfilename, 'n_steps');
validateattributes(dpf.T_ocp, {'numeric'}, ...
    {'real', 'finite', 'scalar', 'positive'}, mfilename, 'dpf.T_ocp');
validateattributes(dpf.T_dyn, {'numeric'}, ...
    {'real', 'finite', 'scalar', 'positive'}, mfilename, 'dpf.T_dyn');

x0 = reshape(x0, 1, []);
assert(all(x0 >= reshape(dpf.lb, 1, [])) && ...
       all(x0 <= reshape(dpf.ub, 1, [])), ...
    'The initial state must be inside the state grid.');

% Number of integration steps per control interval.
ratio = dpf.T_ocp / dpf.T_dyn;
n_sub = round(ratio);
assert(n_sub >= 1 && abs(ratio - n_sub) < 1e-9, ...
    'T_ocp must be a positive integer multiple of T_dyn.');
N = n_steps * n_sub;

% Allocate simulation data. N inputs produce N+1 states.
sim.x = zeros(N+1, dpf.n_states);
sim.u = zeros(N, dpf.n_inputs);
sim.t_x = (0:N)' * dpf.T_dyn;
sim.t_u = (0:N-1)' * dpf.T_dyn;

% Initial condition.
X = num2cell(x0);
sim.x(1,:) = x0;
idx = 1;

% Closed-loop simulation.
for k = 1:n_steps

    % Reevaluate the policy using the actual simulated state.
    u = yadpf_vipolicy(dpf, reshape(cell2mat(X), 1, []));
    U = num2cell(u);

    % Hold the input for one control interval.
    for j = 1:n_sub
        sim.u(idx,:) = u;
        X = dpf.state_update_fn(X, U, dpf.T_dyn);

        % Use the same endpoint clipping convention as yadpf_visolve.
        if j == n_sub
            for i = 1:dpf.n_states
                X{i} = min(max(X{i}, dpf.lb(i)), dpf.ub(i));
            end
        end

        idx = idx + 1;
        sim.x(idx,:) = reshape(cell2mat(X), 1, []);
    end
end

end
