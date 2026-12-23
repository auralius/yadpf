function u = yadpf_vipolicy(dpf, x)
% YADPF_VIPOLICY  Evaluate a stationary optimal state-feedback policy.
%
%   u = yadpf_vipolicy(dpf, x)
%
% Inputs:
%   dpf - Results returned by yadpf_visolve.
%   x   - Current state vector.
%
% Output:
%   u   - Row vector of optimal control inputs at the nearest grid node.
%
% Requires snap.m and flexible_sub2ind.m.
% States outside the grid are mapped to the nearest boundary node by snap.
% Optimality outside the state grid is not guaranteed.

assert(strcmp(dpf.method, 'vi'), ...
    'yadpf_vipolicy requires a value iteration solution.');
validateattributes(x, {'numeric'}, ...
    {'real', 'finite', 'vector', 'numel', dpf.n_states}, ...
    mfilename, 'x');

% Map the actual state to the nearest state-grid node.
s_sub = cell(1, dpf.n_states);
for i = 1:dpf.n_states
    s_sub{i} = snap(x(i), dpf.lb(i), dpf.ub(i), dpf.nX(i));
end

% Convert the multidimensional grid subscripts to a linear state index.
s_id = flexible_sub2ind(dpf.nX, s_sub{:});

% Read the optimal input for each input dimension.
u = zeros(1, dpf.n_inputs);
for i = 1:dpf.n_inputs
    u_id = dpf.U_star_matrix{i}(s_id);
    u(i) = dpf.inputs{i}(u_id);
end

end
