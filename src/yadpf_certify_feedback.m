function cert = yadpf_certify_feedback(dpf,region,model,opts)
% Regional online feedback certificate for an explicitly exported finite table.
% cert = yadpf_certify_feedback(dpf,region,model,opts)
% region = [lower_row; upper_row], closed initial rectangle.
% Solve and trace first with existing YADPF. This function creates a distinct
% online policy from U_star_matrix, quantizes only its input, and certifies
% the actual exported table against the declared affine sampled OCP.
%
% opts.subdivisions=1 (initial-region tiling, not policy grid)
% opts.policy=[] (default table from solved DP, or an explicit alternative)
% opts.mode='reachable', opts.samples=1025, opts.max_boxes=20000
% opts.state_bits=32, opts.hill_subdivisions=1
% opts.lower_witness='' (reuse v0.2/v0.3 per-cell lower witnesses, checked anew)
% opts.python='python', opts.output_dir='' (temporary)
if nargin<3 || isempty(model)
    assert(isfield(dpf,'cert_model'),'Provide model or use yadpf_affine_ocp.');
    model=dpf.cert_model;
end
if nargin<4 || isempty(opts), opts=struct(); end
defaults=struct('subdivisions',1,'policy',[],'mode','reachable','samples',1025, ...
    'max_cells',256,'max_boxes',20000,'state_bits',32,'hill_subdivisions',1, ...
    'match_tol',1e-9,'python',getenv('YADPF_PYTHON'),'output_dir','','lower_witness','');
names=fieldnames(defaults);
for i=1:numel(names), if ~isfield(opts,names{i}), opts.(names{i})=defaults.(names{i}); end, end
if isempty(opts.python),opts.python='python';end
opts.mode=validatestring(opts.mode,{'reachable','box'});
validateattributes(opts.samples,{'numeric'},{'scalar','integer','>=',2});
validateattributes(opts.max_cells,{'numeric'},{'scalar','integer','positive'});
validateattributes(opts.max_boxes,{'numeric'},{'scalar','integer','positive'});
validateattributes(opts.state_bits,{'numeric'},{'scalar','integer','>=',16,'<=',52});
validateattributes(opts.hill_subdivisions,{'numeric'},{'scalar','integer','>=',1,'<=',32});
validateattributes(opts.match_tol,{'numeric'},{'scalar','real','finite','positive'});
assert(~isfield(dpf,'hold_method')||strcmpi(dpf.hold_method,'zoh'),'Only ZOH supported.');
n=numel(dpf.states);m=numel(dpf.inputs);N=dpf.n_horizon-1;
model=yadpf_cert_model(model,n,m);
base=yadpf_feedback_table(dpf);
lo=base.lo(:);hi=base.hi(:);actions=base.actions;
if isempty(opts.policy)
    policy=base;
else
    policy=opts.policy;
    % Alternative table must use the same declared hard box, horizon and
    % ordered joint action set. Its cut grid need not equal the DP grid.
    assert(isequal(policy.lo,base.lo)&&isequal(policy.hi,base.hi)&& ...
        policy.N==N&&isequal(policy.actions,actions)&&numel(policy.cuts)==n, ...
        'Alternative policy does not match declared OCP.');
end
cut_counts=cellfun(@numel,policy.cuts);
cuts=[];
for i=1:n
    c=double(policy.cuts{i}(:).');
    assert(all(isfinite(c))&&all(c>lo(i)&c<hi(i))&&all(diff(c)>0),'Invalid cuts.');
    policy.cuts{i}=c;
    cuts=[cuts c]; %#ok<AGROW>
end
P=prod(cut_counts+1);
validateattributes(policy.action_ids,{'numeric'},{'real','finite','integer','size',[N P], ...
    '>=',1,'<=',size(actions,1)});
action_ids=uint32(policy.action_ids);
policy.action_ids=action_ids;
validateattributes(region,{'numeric'},{'real','finite','size',[2 n]});
region=double(region);region_lo=region(1,:);region_hi=region(2,:);
assert(all(region_lo>=lo.' & region_hi<=hi.' & region_lo<=region_hi),'Invalid initial region.');
ns=double(opts.subdivisions(:).');
if isscalar(ns),ns=repmat(ns,1,n);end
validateattributes(ns,{'numeric'},{'real','finite','vector','numel',n,'integer','positive'});
assert(all(ns(region_lo==region_hi)==1),'Singleton axes require one subdivision.');
C=prod(ns);
assert(isfinite(C)&&C<=opts.max_cells,'Initial partition exceeds opts.max_cells.');
edges=cell(1,n);idx=cell(1,n);ranges=cell(1,n);
for i=1:n
    edges{i}=linspace(region_lo(i),region_hi(i),ns(i)+1);
    if region_lo(i)<region_hi(i),assert(all(diff(edges{i})>0),'Collapsed initial subdivision.');end
    ranges{i}=1:ns(i);
end
[idx{:}]=ndgrid(ranges{:});
cell_lo=zeros(C,n);cell_hi=zeros(C,n);
for i=1:n
    e=edges{i};ids=idx{i}(:);
    cell_lo(:,i)=reshape(e(ids),[],1);cell_hi(:,i)=reshape(e(ids+1),[],1);
end
% Use existing reference physical trace for the SAME numerical declaration
% consistency checks as v0.2. Its sequence is not used by the online proof.
assert(isfield(dpf,'x_star')&&numel(dpf.x_star)==n,'Run yadpf_trace first.');
x0=reshape(cellfun(@(v) v(1),dpf.x_star),1,[]);
ratio=dpf.T_ocp/dpf.T_dyn;r=round(ratio);
assert(isfinite(ratio)&&dpf.T_dyn>0&&dpf.T_ocp>0&&r>=1&& ...
    abs(ratio-r)<=1e-10*max(1,ratio),'Invalid sampling ratio.');
trace=check_trace(dpf,model,x0,N,r,actions,opts.match_tol);
if isempty(opts.output_dir)
    run_dir=tempname;mkdir(run_dir);
    cleanup=onCleanup(@()rmdir(run_dir,'s')); %#ok<NASGU>
    retained=false;
else
    assert(isfolder(opts.output_dir),'opts.output_dir must exist.');
    run_dir=tempname(char(opts.output_dir));mkdir(run_dir);retained=true;
end
mat_path=fullfile(run_dir,'ocp.mat');
fb_path=fullfile(run_dir,'feedback.mat');
json_path=fullfile(run_dir,'feedback_certificate.json');
payload=model;payload.schema_version=1;payload.lo=lo;payload.hi=hi;
payload.actions=actions;payload.x0=x0(:);payload.trace=trace;payload.N=N;
save(mat_path,'-struct','payload','-v7');
schema_version=1;
save(fb_path,'schema_version','region_lo','region_hi','cell_lo','cell_hi', ...
    'cut_counts','cuts','action_ids','-v7');
script=fullfile(fileparts(mfilename('fullpath')),'yadpf_certify_feedback.py');
assert(isfile(script),'Place Python backend beside this wrapper.');
cmd=sprintf(['%s %s --mat %s --feedback %s --json %s --mode %s --samples %d' ...
    ' --max-boxes %d --state-bits %d --hill-subdivisions %d'], ...
    quote_arg(opts.python),quote_arg(script),quote_arg(mat_path),quote_arg(fb_path), ...
    quote_arg(json_path),opts.mode,opts.samples,opts.max_boxes,opts.state_bits,opts.hill_subdivisions);
if ~isempty(opts.lower_witness)
    assert(isfile(opts.lower_witness),'Lower witness file missing.');
    cmd=[cmd ' --reuse-lower ' quote_arg(opts.lower_witness)];
end
[status,output]=system(cmd);fprintf('%s',output);
if status~=0||~isfile(json_path)
    if retained,fprintf('Failed-run inputs: %s\n',run_dir);end
    error('yadpf_certify_feedback:Inconclusive', ...
        'No complete feedback certificate issued (status %d).\n%s',status,output);
end
cert=jsondecode(fileread(json_path));
assert(cert.certified&&cert.n_initial_cells==C&&strcmp(cert.policy_type,'quantized_online_feedback_lookup'), ...
    'Unexpected result.');
cert.policy=policy;cert.artifact_dir='';
if retained,cert.artifact_dir=run_dir;end
fprintf('\n--- YADPF regional online feedback certificate ---\n');
fprintf('Initial cells              : %d\n',C);
fprintf('Policy nodes               : %d\n',P);
fprintf('Regional cost lower        : %s\n',cert.lower_decimal);
fprintf('Regional policy cost upper : %s\n',cert.upper_decimal);
fprintf('Uniform optimality gap     : %s\n',cert.gap_decimal);
fprintf('Minimum sampled box slack  : %.12g\n',cert.min_sampled_slack);
fprintf('Peak reachable cells       : %d\n',cert.peak_boxes);
fprintf('Lower / upper time (s)     : %.3f / %.3f\n',cert.lower_seconds,cert.upper_seconds);
if retained,fprintf('Proof artifacts            : %s\n',run_dir);end
fprintf('Scope: sampled model, actual quantized online lookup; not the continuous greedy tracer or MCU.\n');
end

function trace=check_trace(dpf,M,x0,N,r,actions,tol)
n=numel(x0); m=size(actions,2);
assert(isfield(dpf,'u_star_unsimulated')&&numel(dpf.u_star_unsimulated)==m,'Trace missing.');
trace=zeros(N,m);
for i=1:m
    u=dpf.u_star_unsimulated{i};
    assert(numel(u)==N,'Expected exactly N ZOH actions.');
    trace(:,i)=double(u(:));
end
assert(all(ismember(trace,actions,'rows')),'Trace contains illegal action.');
assert(isfield(dpf,'x_star')&&numel(dpf.x_star)==n,'Physical trace missing.');
xs=zeros(n,N+1);
for i=1:n
    v=dpf.x_star{i};
    assert(numel(v)==N*r+1,'Physical trace length inconsistent with sampling ratio.');
    xs(i,:)=reshape(v(1:r:end),1,[]);
end
compare(xs(:,1),x0(:),tol,'initial state');
for k=1:N
    x=xs(:,k);u=trace(k,:).';
    compare(xs(:,k+1),M.A*x+M.B*u+M.c,tol,'sampled transition');
    uerr=u-M.u_ref;
    l=state_cost(x,M,false)+uerr.'*M.R*uerr;
    actual=dpf.stage_cost_fn(num2cell(x.'),num2cell(u.'),k,dpf.T_ocp);
    compare(actual,l,tol,'stage cost');
    if isfield(dpf,'trace_stage_cost'),compare(dpf.trace_stage_cost(k),l,tol,'stored stage cost');end
end
phi=state_cost(xs(:,end),M,true);
compare(dpf.terminal_cost_fn(num2cell(xs(:,end).')),phi,tol,'terminal cost');
if isfield(dpf,'trace_terminal_cost'),compare(dpf.trace_terminal_cost,phi,tol,'stored terminal cost');end
end

function J=state_cost(x,M,terminal)
if strcmp(M.cost_type,'quadratic')
    z=x-M.x_ref;
    if terminal, J=z.'*M.Qf*z; else, J=z.'*M.Q*z; end
else
    z=M.H*x; J=(z^3/(1+z^3)-M.target)^2;
    if terminal, J=M.terminal_weight*J; else, J=M.weight*J; end
end
end

function compare(a,b,tol,label)
a=double(a(:));b=double(b(:));
assert(numel(a)==numel(b)&&all(isfinite(a))&&all(isfinite(b)), ...
    'Unexpected %s dimensions/nonfinite values.',label);
assert(all(abs(a-b)<=tol.*max(1,max(abs(a),abs(b)))), ...
    'Declared model disagrees with representative trace: %s.',label);
end

function q=quote_arg(s)
s=char(s);
assert(isrow(s)&&~isempty(s)&&~any(s==char(10)|s==char(13)),'Invalid path.');
if ispc
    assert(~any(ismember(s,['"' '%' '!'])),'Unsupported Windows path character.');
    q=['"' s '"'];
else
    a=char(39);q=[a strrep(s,a,[a '"' a '"' a]) a];
end
end
