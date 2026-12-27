function dpf = yadpf_trace(dpf,x0)
% Forward tracing with ZOH: snap-based policy or interpolated feedback.
%
% Syntax: dpf = yadpf_trace(dpf,x0)
%
% In both cases, the chosen input is held for the entire T_ocp interval.
% Snap: follow the original grid descendant matrix.
% Linear: at the actual physical state, evaluate all candidate successors
% and interpolate the next-stage value function stored in J_history.
%
% Author:
%   Auralius Manurung
%   Universitas Pertamina
%   auralius.manurung@ieee.org

%------------- BEGIN CODE --------------

is_linear = isfield(dpf,'value_method') && strcmp(dpf.value_method,'linear');
assert(~isfield(dpf,'hold_method') || ~strcmp(dpf.hold_method,'linear'), ...
    'This tracing function supports ZOH only.');
nx = dpf.n_states;
nu = dpf.n_inputs;
H = dpf.n_horizon;
N = H-1;
r = round(dpf.T_ocp/dpf.T_dyn);
ratio = dpf.T_ocp/dpf.T_dyn;
assert(isfinite(ratio) && dpf.T_dyn>0 && dpf.T_ocp>0 && ...
    r>=1 && abs(ratio-r)<=1e-10*max(1,ratio), ...
    'T_ocp/T_dyn must be a positive integer.');
validateattributes(x0,{'numeric'},{'real','finite','vector','numel',nx});
x0 = double(x0(:));
lb = dpf.lb(:);
ub = dpf.ub(:);
assert(all(x0>=lb & x0<=ub),'Initial state outside the state grid.');
X = num2cell(x0.');

if is_linear
    assert(isfield(dpf,'J_history') && ...
        isequal(size(dpf.J_history),[dpf.nXX H]), ...
        'Solve with linear value interpolation first.');
    % All joint input combinations, in the same ordering as the solver.
    b = flexible_ind2sub(dpf.nU,(1:dpf.nUU)');
    U_candidates = cell(1,nu);
    for i = 1:nu
        U_candidates{i} = reshape(dpf.inputs{i}(b{i}),[],1);
    end
    penalty = dpf.boundary_penalty;
    dpf.trace_predicted_cost = interpolate_value(dpf.states,dpf.nX, ...
        dpf.J_history(:,1),X);
else
    % Locate the original snapped initial state.
    sub = cell(1,nx);
    for i = 1:nx
        if dpf.nX(i)==1
            sub{i} = 1;
        else
            sub{i} = snap(x0(i),lb(i),ub(i),dpf.nX(i));
        end
    end
    s_id = double(flexible_sub2ind(dpf.nX,sub{:}));
    dpf.trace_predicted_cost = dpf.J(s_id);
end

% Store all physical substeps, including the final time.
x = zeros(nx,N*r+1);
u = zeros(nu,N*r+1);
x_lores = zeros(nx,H);
u_lores = zeros(nu,N);
stage_cost = zeros(1,N);
x(:,1) = x0;
if is_linear
    x_lores(:,1) = x0;
else
    for i = 1:nx
        x_lores(i,1) = dpf.states{i}(sub{i});
    end
end
fprintf('Forward tracing, please wait...\n');

for k = 1:N
    j0 = (k-1)*r+1;

    if is_linear
        % The initial state here is the ACTUAL physical state, not a
        % snapped grid node. Evaluate every candidate over one T_ocp.
        X0 = cellfun(@(v) repmat(v,dpf.nUU,1),X,'UniformOutput',false);
        X_next = X0;
        for j = 1:r
            X_next = dpf.state_update_fn(X_next,U_candidates,dpf.T_dyn);
        end

        infeasible = false(dpf.nUU,1);
        for i = 1:nx
            v = expand_array(X_next{i},[dpf.nUU 1],'state_update_fn');
            assert(all(isfinite(v(:))), 'Nonfinite state transition.');
            tol = 16*eps(max(1,max(abs([lb(i) ub(i)]))));
            infeasible = infeasible | v<lb(i)-tol | v>ub(i)+tol;
            X_next{i} = min(max(v,lb(i)),ub(i));
        end
        C = expand_array(dpf.stage_cost_fn(X0,U_candidates,k,dpf.T_ocp), ...
            [dpf.nUU 1],'stage_cost_fn');
        assert(all(isfinite(C(:))), 'Use finite stage costs in this solver.');
        J_next = interpolate_value(dpf.states,dpf.nX, ...
            dpf.J_history(:,k+1),X_next);
        Q = C+J_next;
        Q(infeasible) = Q(infeasible)+penalty;
        [~,idx] = min(Q);
        U = cellfun(@(v) v(idx),U_candidates,'UniformOutput',false);
    else
        % Original lookup of the optimal input and its grid descendant.
        U = cell(1,nu);
        for i = 1:nu
            U{i} = dpf.inputs{i}(dpf.U_star_matrix{i}(k,s_id));
        end
        s_id = double(dpf.descendant_matrix(k,s_id));
        sub = flexible_ind2sub(dpf.nX,s_id);
        for i = 1:nx
            x_lores(i,k+1) = dpf.states{i}(sub{i});
        end
    end

    % Common ZOH physical simulation for both methods.
    u_lores(:,k) = reshape(cell2mat(U),[],1);
    C = dpf.stage_cost_fn(X,U,k,dpf.T_ocp);
    assert(isnumeric(C) && isreal(C) && isscalar(C) && isfinite(C), ...
        'Expected a finite scalar realized stage cost.');
    stage_cost(k) = C;
    for j = j0:j0+r-1
        u(:,j) = u_lores(:,k);
        X = dpf.state_update_fn(X,U,dpf.T_dyn);
        xx = reshape(cell2mat(X),[],1);
        assert(numel(xx)==nx && all(isfinite(xx)), 'Invalid simulated state.');
        x(:,j+1) = xx;
    end
    % No clipping: report the actual behavior and any bound violations.
    if is_linear
        x_lores(:,k+1) = x(:,j0+r);
    end
end
u(:,end) = u(:,end-1); % endpoint for plotting only (not another control decision)

% Preserve the usual YADPF result fields.
dpf.x_star = cell(1,nx);
dpf.x_star_unsimulated = cell(1,nx);
for i = 1:nx
    dpf.x_star{i} = x(i,:).';
    dpf.x_star_unsimulated{i} = x_lores(i,:).';
end
% In linear mode x_star_unsimulated contains physical samples at T_ocp.
% It is NOT a trajectory through the projected descendant matrix.
dpf.u_star = cell(1,nu);
dpf.u_star_unsimulated = cell(1,nu);
for i = 1:nu
    dpf.u_star{i} = u(i,:).';
    dpf.u_star_unsimulated{i} = u_lores(i,:).';
end
dpf.t_star = (0:N*r)'*dpf.T_dyn;
dpf.trace_stage_cost = stage_cost;
dpf.trace_terminal_cost = dpf.terminal_cost_fn(X);
assert(isscalar(dpf.trace_terminal_cost) && isfinite(dpf.trace_terminal_cost), ...
    'Expected a finite scalar terminal cost.');
dpf.trace_cost = sum(stage_cost)+dpf.trace_terminal_cost;
dpf.trace_max_violation = max([0; ...
    reshape(bsxfun(@minus,lb,x),[],1); ...
    reshape(bsxfun(@minus,x,ub),[],1)]);
if dpf.trace_max_violation>16*eps(max(1,max(abs([lb;ub]))))
    warning('yadpf_trace:StateViolation', ...
        'Unclipped physical trace exceeds bounds by %.6g.',dpf.trace_max_violation);
end
fprintf('Complete!\n');
end

% Same interpolation as used in backward recursion.
% Singleton axes do not require interpolation.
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
