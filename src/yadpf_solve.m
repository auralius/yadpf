function dpf = yadpf_solve(dpf, value_method)
% Solve an optimal control problem by backward dynamic programming (ZOH).
%
% Syntax:  dpf = yadpf_solve(dpf)          % Original snap method
%          dpf = yadpf_solve(dpf,'snap')
%          dpf = yadpf_solve(dpf,'linear') % Interpolate the value function
%
% Both methods use zero-order hold. 'linear' does NOT mean linear input
% hold. The legacy argument 'zoh' is accepted as an alias for 'snap'.
%
% Author:
%   Auralius Manurung
%   Universitas Pertamina
%   auralius.manurung@ieee.org

%------------- BEGIN CODE --------------

if nargin < 2, value_method = 'snap'; end
if strcmpi(value_method,'zoh'), value_method = 'snap'; end
value_method = validatestring(value_method,{'snap','linear'});
is_linear = strcmp(value_method,'linear');
assert(dpf.n_horizon>=2 && dpf.n_horizon==floor(dpf.n_horizon), ...
    'n_horizon must be an integer >= 2.');
assert(~isfield(dpf,'hold_method') || ~strcmp(dpf.hold_method,'linear'), ...
    'Start with the original physical problem, not an augmented FOH result.');

LARGE_NUMBER = 1e10;
dpf.states = reshape(dpf.states,1,[]);
dpf.inputs = reshape(dpf.inputs,1,[]);
n_states = numel(dpf.states);
n_inputs = numel(dpf.inputs);
nX = cellfun(@numel,dpf.states);
nU = cellfun(@numel,dpf.inputs);
assert(n_states>=1 && n_inputs>=1 && all(nX>=1) && all(nU>=1), ...
    'State and input grids must be nonempty.');
for i = 1:n_states
    g = dpf.states{i};
    assert(isnumeric(g) && isreal(g) && isvector(g) && ...
        all(isfinite(g(:))) && all(diff(g(:))>0), ...
        'State grids must be finite and strictly increasing.');
    dpf.states{i} = double(g(:).');
    if ~is_linear && numel(g)>2
        dg = diff(double(g(:)));
        uniform_tol = 64*eps(max(1,max(abs(double(g(:))))));
        assert(max(abs(dg-dg(1)))<=uniform_tol, ...
            'The snap solver requires uniformly spaced state grids.');
    end
end
for i = 1:n_inputs
    g = dpf.inputs{i};
    assert(isnumeric(g) && isreal(g) && isvector(g) && all(isfinite(g(:))), ...
        'Input grids must be finite vectors.');
    dpf.inputs{i} = double(g(:).');
end
ub = cellfun(@max,dpf.states);
lb = cellfun(@min,dpf.states);
nXX = prod(nX);
nUU = prod(nU);
assert(nXX*nUU<=double(intmax('uint32')), ...
    'State-action indices exceed uint32 range.');
ratio = dpf.T_ocp/dpf.T_dyn;
n_iter = round(ratio);
assert(isfinite(ratio) && dpf.T_dyn>0 && dpf.T_ocp>0 && ...
    n_iter>=1 && abs(ratio-n_iter)<=1e-10*max(1,ratio), ...
    'T_ocp/T_dyn must be a positive integer.');

fprintf('Horizons : %i stages\n',dpf.n_horizon);
fprintf('State    : %i nodes\n',nXX);
fprintf('Input    : %i nodes\n',nUU);
fprintf('Value function: %s (ZOH)\n',value_method);

% Calculate terminal cost at the state grid nodes.
fprintf('Calculating terminal cost...\n');
X = generate_X();
J = dpf.terminal_cost_fn(X);
J = expand_array(J,[1 nXX],'terminal_cost_fn');
if is_linear
    assert(all(isfinite(J(:))), 'Use finite terminal costs for linear interpolation.');
end
clear X;

% Create X and U: nUU rows of inputs, nXX columns of states.
X = generate_X_for_all_U();
U = generate_U_for_all_X();

% Simulate one control interval, with the SAME U at every substep.
fprintf('Simulating the system one step ahead...\n');
for i = 1:n_iter
    X = dpf.state_update_fn(X,U,dpf.T_dyn);
end

% Retain the actual successor coordinates for linear interpolation.
% Detect boundary violations BEFORE projecting/clamping.
fprintf('Applying the boundaries...\n');
X_next = cell(1,n_states);
r = cell(1,n_states);
infeasible = false(nUU,nXX);
for i = 1:n_states
    v = expand_array(X{i},[nUU nXX],'state_update_fn');
    assert(all(isfinite(v(:))), 'Nonfinite state transition.');
    tol = 16*eps(max(1,max(abs([lb(i) ub(i)]))));
    infeasible = infeasible | v<lb(i)-tol | v>ub(i)+tol;
    X_next{i} = min(max(v,lb(i)),ub(i)); % interpolation queries only
    if nX(i)==1
        r{i} = ones(nUU,nXX);
    elseif is_linear
        % Retain a nearest-node proxy for compatibility/diagnostics.
        % It is NOT used to evaluate the interpolated cost-to-go.
        r{i} = interp1(dpf.states{i},1:nX(i),X_next{i},'nearest');
    else
        % Preserve the user's original snap.m (floor, round or ceil).
        r{i} = snap(v,lb(i),ub(i),nX(i));
    end
end
next_ind = flexible_sub2ind(nX,r{:});
clear X r;
if ~is_linear, clear X_next; end
fprintf('Complete!\n');

% Reload current grid states for the stage cost.
X = generate_X_for_all_U();
descendant_matrix = zeros(dpf.n_horizon,nXX,'uint32');
U_star_matrix(1:n_inputs) = deal({zeros(dpf.n_horizon,nXX,'uint32')});

% Store every value function only when needed by continuous tracing.
if is_linear
    J_history = zeros(nXX,dpf.n_horizon);
    J_history(:,end) = J(:);
else
    J_history = [];
end

fprintf('Running backward dynamic programming algorithm...\n');
fprintf('Stage-');
ll = 0;
for k = dpf.n_horizon-1:-1:1
    fprintf(repmat('\b',1,ll));
    ll = fprintf('%i',k);
    J_old = J;

    % The ONLY difference in the Bellman update: how J_old is evaluated.
    if is_linear
        J_next = interpolate_value(dpf.states,nX,J_old,X_next);
    else
        J_next = reshape(J_old(next_ind),nUU,nXX);
    end
    C = expand_array(dpf.stage_cost_fn(X,U,k,dpf.T_ocp), ...
        [nUU nXX],'stage_cost_fn');
    if is_linear
        assert(all(isfinite(C(:))), 'Use finite stage costs for linear interpolation.');
    end
    Q = C + J_next;
    Q(infeasible) = Q(infeasible)+LARGE_NUMBER;

    % Original minimization and table storage.
    [J_min,J_min_idx] = min(Q,[],1);
    descendant_matrix(k,:) = reshape( ...
        next_ind(fastsub2ind2([nUU nXX],J_min_idx,1:nXX)),1,[]);
    b = flexible_ind2sub(nU,J_min_idx);
    for i = 1:n_inputs
        U_star_matrix{i}(k,:) = b{i};
    end
    J(1:nXX) = J_min;
    if is_linear
        J_history(:,k) = J_min(:);
    end
end
fprintf('\nComplete!\n');

% Store results.
dpf.J = J;
dpf.J_history = J_history;
dpf.descendant_matrix = descendant_matrix;
dpf.descendant_is_proxy = is_linear;
dpf.U_star_matrix = U_star_matrix;
dpf.n_states = n_states;
dpf.n_inputs = n_inputs;
dpf.nX = nX;
dpf.nU = nU;
dpf.lb = lb;
dpf.ub = ub;
dpf.nUU = nUU;
dpf.nXX = nXX;
dpf.method = 'dpa';
dpf.hold_method = 'zoh';
dpf.value_method = value_method;
dpf.n_physical_states = n_states;
dpf.physical_states = dpf.states;
dpf.boundary_penalty = LARGE_NUMBER;

    function X = generate_X()
        sub = flexible_ind2sub(nX,1:nXX);
        X = cell(1,n_states);
        for ii = 1:n_states
            X{ii} = dpf.states{ii}(sub{ii});
        end
    end

    function X = generate_X_for_all_U()
        sub = flexible_ind2sub(nX,fastreprowvec(1:nXX,nUU));
        X = cell(1,n_states);
        for ii = 1:n_states
            X{ii} = reshape(dpf.states{ii}(sub{ii}),nUU,nXX);
        end
    end

    function U = generate_U_for_all_X()
        sub = flexible_ind2sub(nU,fastrepcolvec((1:nUU)',nXX));
        U = cell(1,n_inputs);
        for ii = 1:n_inputs
            U{ii} = reshape(dpf.inputs{ii}(sub{ii}),nUU,nXX);
        end
    end
end

% Use MATLAB's ordinary interpolation functions; ignore singleton axes.
function V = interpolate_value(states,nX,J,X_next)
active = find(nX>1);
if isempty(active)
    V = repmat(J(1),size(X_next{1}));
elseif numel(active)==1
    i = active(1);
    V = interp1(states{i}(:),J(:),X_next{i},'linear');
else
    V = interpn(states{active},reshape(J,nX(active)),X_next{active},'linear');
end
V = reshape(V,size(X_next{1}));
end

function A = expand_array(A,sz,label)
if isscalar(A)
    A = repmat(A,sz);
elseif isvector(A) && any(sz==1) && numel(A)==prod(sz)
    A = reshape(A,sz);
end
assert(isnumeric(A) && isreal(A) && isequal(size(A),sz), ...
    '%s returned an unexpected array size.',label);
end
