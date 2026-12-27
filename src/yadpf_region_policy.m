function [U,cell_id] = yadpf_region_policy(cert,x0)
% Select the certified fixed sequence (N rows, m inputs). Use x0 ONCE.
% On a cell boundary the first matching closed cell is selected; all adjacent
% cells are certified including their boundaries. This is NOT feedback.
assert(isfield(cert,'certified')&&cert.certified&& ...
    strcmp(cert.policy_type,'initial_box_fixed_sequence'),'Regional certificate required.');
p=cert.policy;
x0=double(x0(:).');
assert(size(p.cell_lo,2)==numel(x0)&&all(isfinite(x0)),'Invalid initial state.');
inside=all(bsxfun(@ge,x0,p.cell_lo)&bsxfun(@le,x0,p.cell_hi),2);
cell_id=find(inside,1);
assert(~isempty(cell_id),'Initial state outside certified region.');
U=p.traces(:,:,cell_id);
end
