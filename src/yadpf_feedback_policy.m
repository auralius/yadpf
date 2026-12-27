function [u,action_id,cell_id] = yadpf_feedback_policy(policy,x,k)
% Evaluate the actual exported table at one sampled feedback stage.
% x can be a row or column; k=1,...,N, with exact upper-bin tie rule.
% Returns a column joint action. No interpolation or plant-state snapping.
validateattributes(x,{'numeric'},{'real','finite','vector','numel',numel(policy.cuts)});
validateattributes(k,{'numeric'},{'scalar','integer','>=',1,'<=',policy.N});
x=double(x(:).');
assert(all(x>=policy.lo&x<=policy.hi),'State outside declared policy box.');
cell_id=1; stride=1;
for i=1:numel(policy.cuts)
    c=policy.cuts{i};
    b=sum(x(i)>=c); % zero-based bin, binary64 thresholds are exported exactly
    cell_id=cell_id+b*stride;
    stride=stride*(numel(c)+1);
end
action_id=double(policy.action_ids(k,cell_id));
u=policy.actions(action_id,:).';
end
