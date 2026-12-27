function out = yadpf_feedback_simulate(dpf,policy,x0)
% Numerical ZOH feedback replay using original callbacks (not a proof).
% Evaluate policy at each T_ocp, simulate T_dyn substeps, no state snapping.
n=numel(dpf.states);m=numel(dpf.inputs);N=dpf.n_horizon-1;
assert(policy.N==N,'Policy horizon mismatch.');
ratio=dpf.T_ocp/dpf.T_dyn;r=round(ratio);
assert(isfinite(ratio)&&r>=1&&abs(r-ratio)<=1e-10*max(1,ratio),'Invalid sampling ratio.');
validateattributes(x0,{'numeric'},{'real','finite','vector','numel',n});
x=double(x0(:));X=num2cell(x.');
out.x=zeros(n,N+1);out.u=zeros(m,N);out.action_ids=zeros(N,1);
out.x(:,1)=x;out.stage_cost=zeros(1,N);
for k=1:N
    [u,aid]=yadpf_feedback_policy(policy,x,k);
    U=num2cell(u.');
    out.u(:,k)=u;out.action_ids(k)=aid;
    out.stage_cost(k)=dpf.stage_cost_fn(X,U,k,dpf.T_ocp);
    for j=1:r, X=dpf.state_update_fn(X,U,dpf.T_dyn); end
    x=reshape(cell2mat(X),[],1);
    assert(numel(x)==n&&all(isfinite(x)),'Invalid state update.');
    out.x(:,k+1)=x;
end
out.terminal_cost=dpf.terminal_cost_fn(X);
out.cost=sum(out.stage_cost)+out.terminal_cost;
out.t=(0:N)*dpf.T_ocp;
out.max_sampled_violation=max([0;reshape(policy.lo(:)-out.x,[],1); ...
                                  reshape(out.x-policy.hi(:),[],1)]);
end
