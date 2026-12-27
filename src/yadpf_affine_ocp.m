function dpf = yadpf_affine_ocp(dpf,model)
% Optional constructor: build YADPF callbacks from the SAME declared OCP model
% that the independent verifier will use. Does not solve/trace anything.
% A,B,c are already-discrete ONE-control-stage coefficients. For this
% constructor the user must choose T_dyn = T_ocp (one callback per stage).
assert(dpf.T_dyn==dpf.T_ocp && dpf.T_ocp>0, ...
    'yadpf_affine_ocp requires T_dyn=T_ocp; supply one-stage discrete A,B,c.');
model=yadpf_cert_model(model,numel(dpf.states),numel(dpf.inputs));
T=dpf.T_ocp;
dpf.state_update_fn=@(X,U,dt) step(X,U,dt,model,T);
dpf.stage_cost_fn=@(X,U,k,dt) cost(X,U,k,dt,model,T);
dpf.terminal_cost_fn=@(X) state_cost(X,model,true);
dpf.cert_model=model;
end

function Y=step(X,U,dt,M,T)
assert(dt==T,'Unexpected callback sampling period.');
Y=cell(size(X));
for i=1:numel(X)
    v=M.c(i)+0.*X{1};
    for j=1:numel(X), v=v+M.A(i,j).*X{j}; end
    for j=1:numel(U), v=v+M.B(i,j).*U{j}; end
    Y{i}=v;
end
end

function J=cost(X,U,~,dt,M,T)
assert(dt==T,'Unexpected stage-cost sampling period.');
V=cell(size(U));
for i=1:numel(U), V{i}=U{i}-M.u_ref(i); end
J=state_cost(X,M,false)+quad(V,M.R);
end

function J=state_cost(X,M,terminal)
switch M.cost_type
    case 'quadratic'
        V=cell(size(X));
        for i=1:numel(X), V{i}=X{i}-M.x_ref(i); end
        if terminal, J=quad(V,M.Qf); else, J=quad(V,M.Q); end
    case 'hill'
        z=0.*X{1};
        for i=1:numel(X), z=z+M.H(i).*X{i}; end
        J=(z.^3./(1+z.^3)-M.target).^2;
        if terminal, J=M.terminal_weight.*J; else, J=M.weight.*J; end
end
end

function J=quad(V,Q)
J=0.*V{1};
for i=1:numel(V)
    for j=1:numel(V)
        J=J+Q(i,j).*V{i}.*V{j};
    end
end
end
