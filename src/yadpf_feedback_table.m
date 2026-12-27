function policy = yadpf_feedback_table(dpf)
% Create a finite online nearest-node lookup policy from the solved DP table.
% Quantize ONLY the observed state, not the state-update function or plant.
% Midpoints are stored binary64 thresholds; a tie selects the upper bin.
% The table is a separate policy from the continuous-greedy yadpf_trace.
assert(isfield(dpf,'U_star_matrix'),'Solve the OCP first.');
assert(~isfield(dpf,'hold_method') || strcmpi(dpf.hold_method,'zoh'), ...
    'Only ZOH supported.');
n=numel(dpf.states); m=numel(dpf.inputs); N=dpf.n_horizon-1;
nX=cellfun(@numel,dpf.states); nU=cellfun(@numel,dpf.inputs);
assert(N>=1 && all(nX>=1) && all(nU>=1),'Invalid grid/horizon.');
policy.cuts=cell(1,n);
policy.lo=zeros(1,n); policy.hi=zeros(1,n);
for i=1:n
    g=double(dpf.states{i}(:).');
    assert(all(isfinite(g))&&all(diff(g)>0),'Invalid state grid.');
    policy.lo(i)=g(1); policy.hi(i)=g(end);
    policy.cuts{i}=g(1:end-1)/2+g(2:end)/2;
    c=policy.cuts{i};
    assert(all(c>g(1)&c<g(end))&&all(diff(c)>0),'Collapsed policy cuts.');
end
grids=cell(1,m);joint=cell(1,m);
for i=1:m, grids{i}=double(dpf.inputs{i}(:)); end
[joint{:}]=ndgrid(grids{:});
policy.actions=zeros(prod(nU),m);
for i=1:m, policy.actions(:,i)=joint{i}(:); end
assert(size(unique(policy.actions,'rows'),1)==size(policy.actions,1), ...
    'Duplicate joint actions unsupported.');
s=prod(nX);
% Joint action IDs use the same column-major order as ndgrid/DP.
ids=ones(N,s,'uint32');stride=1;
for i=1:m
    T=dpf.U_star_matrix{i};
    assert(size(T,1)>=N&&size(T,2)==s,'Invalid optimal action table shape.');
    b=double(T(1:N,:));
    assert(all(b(:)>=1&b(:)<=nU(i)&b(:)==floor(b(:))), ...
        'Invalid DP action indices.');
    ids=ids+uint32((b-1)*stride);
    stride=stride*nU(i);
end
policy.action_ids=ids;
policy.N=N;
end
