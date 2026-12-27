function cert = yadpf_certify(dpf,x0,model,opts)
% YADPF Certification Toolbox v0.1, nominal sampled finite-action OCP.
%
%   cert = yadpf_certify(dpf,x0,model)
%   cert = yadpf_certify(dpf,x0)  % after yadpf_affine_ocp
%   cert = yadpf_certify(dpf,x0,model,opts)
%
% opts.mode='reachable'|'box'|'both'; opts.samples=1025;
% opts.python='python' (or executable path); opts.output_dir=[] (temporary).
% To retain export and proof witness, specify an existing output directory.
%
% model declares the actual complete one-T_ocp sampled dynamics and discrete
% costs. Arbitrary callbacks cannot be proved identical: nominal numerical
% consistency is checked, but the user's declaration is the proof model.
% No ODE, intersample, floating-point execution, regional, or NN guarantee.
if nargin<3 || isempty(model)
    assert(isfield(dpf,'cert_model'), ...
        'Supply model or create the callbacks with yadpf_affine_ocp first.');
    model=dpf.cert_model;
end
if nargin<4 || isempty(opts), opts=struct(); end
if ~isfield(opts,'mode'), opts.mode='reachable'; end
if ~isfield(opts,'samples'), opts.samples=1025; end
if ~isfield(opts,'python')
    opts.python=getenv('YADPF_PYTHON');
    if isempty(opts.python), opts.python='python'; end
end
if ~isfield(opts,'output_dir'), opts.output_dir=''; end
if ~isfield(opts,'match_tol'), opts.match_tol=1e-9; end
opts.mode=validatestring(opts.mode,{'reachable','box','both'});
validateattributes(opts.samples,{'numeric'},{'scalar','integer','>=',2});
validateattributes(opts.match_tol,{'numeric'},{'scalar','real','finite','positive'});
assert(~isfield(dpf,'hold_method') || ~strcmpi(dpf.hold_method,'linear'), ...
    'Only ZOH is supported, not FOH.');
n=numel(dpf.states); m=numel(dpf.inputs);
model=yadpf_cert_model(model,n,m);
validateattributes(x0,{'numeric'},{'real','finite','vector','numel',n});
x0=double(x0(:));
N=dpf.n_horizon-1;
validateattributes(N,{'numeric'},{'scalar','integer','positive'});
lo=cellfun(@min,dpf.states(:)); hi=cellfun(@max,dpf.states(:));
lo=double(lo); hi=double(hi);
assert(all(x0>=lo & x0<=hi),'x0 outside the hard sampled box.');
% Export ALL joint finite actions, not just actions chosen by the trace.
grids=cell(1,m);
for i=1:m
    validateattributes(dpf.inputs{i},{'numeric'},{'real','finite','vector','nonempty'});
    grids{i}=double(dpf.inputs{i}(:));
end
joint=cell(1,m);
[joint{:}]=ndgrid(grids{:});
actions=zeros(numel(joint{1}),m);
for i=1:m, actions(:,i)=joint{i}(:); end
assert(isfield(dpf,'u_star_unsimulated') && numel(dpf.u_star_unsimulated)==m, ...
    'Run yadpf_trace first.');
trace=zeros(N,m);
for i=1:m
    u=dpf.u_star_unsimulated{i};
    assert(numel(u)==N,'Expected exactly N applied ZOH actions (no plot endpoint).');
    trace(:,i)=double(u(:));
end
assert(all(ismember(trace,actions,'rows')),'Trace uses action outside finite grid.');
% Verify correspondence with the traced *physical* sampled states, never
% snapped descendants. This is only a numerical consistency check, not a
% proof of callback equality away from the trace.
ratio=dpf.T_ocp/dpf.T_dyn;
r=round(ratio);
assert(isfinite(ratio)&&dpf.T_dyn>0&&dpf.T_ocp>0&&r>=1 && ...
    abs(r-ratio)<1e-10*max(1,ratio),'Invalid sampling ratio.');
assert(isfield(dpf,'x_star') && numel(dpf.x_star)==n,'Physical trace missing.');
xs=zeros(n,N+1);
for i=1:n
    v=dpf.x_star{i};
    assert(numel(v)==N*r+1,'Physical trace length inconsistent with T_dyn.');
    xs(i,:)=reshape(v(1:r:end),1,[]);
end
assert(all(isfinite(xs(:))),'Nonfinite physical trace.');
compare(xs(:,1),x0,opts.match_tol,'initial state');
for k=1:N
    x=xs(:,k); u=trace(k,:).';
    compare(xs(:,k+1),model.A*x+model.B*u+model.c,opts.match_tol,'sampled transition');
    l=state_cost_numeric(x,model,false)+(u-model.u_ref).'*model.R*(u-model.u_ref);
    actual=dpf.stage_cost_fn(num2cell(x.'),num2cell(u.'),k,dpf.T_ocp);
    compare(actual,l,opts.match_tol,'stage cost callback');
    if isfield(dpf,'trace_stage_cost')
        compare(dpf.trace_stage_cost(k),l,opts.match_tol,'stored stage cost');
    end
end
phi=state_cost_numeric(xs(:,end),model,true);
compare(dpf.terminal_cost_fn(num2cell(xs(:,end).')),phi,opts.match_tol,'terminal cost callback');
if isfield(dpf,'trace_terminal_cost')
    compare(dpf.trace_terminal_cost,phi,opts.match_tol,'stored terminal cost');
end
% Create an isolated run directory, avoiding collisions and stale output.
if isempty(opts.output_dir)
    run_dir=tempname; mkdir(run_dir);
    cleanup=onCleanup(@() rmdir(run_dir,'s')); %#ok<NASGU>
    retained=false;
else
    assert(isfolder(opts.output_dir),'opts.output_dir must exist.');
    run_dir=tempname(char(opts.output_dir)); mkdir(run_dir);
    retained=true;
end
mat_path=fullfile(run_dir,'ocp.mat');
json_path=fullfile(run_dir,'certificate.json');
payload=model;
payload.schema_version=1; payload.lo=lo; payload.hi=hi; payload.actions=actions;
payload.trace=trace; payload.x0=x0; payload.N=N;
save(mat_path,'-struct','payload','-v7');
script=fullfile(fileparts(mfilename('fullpath')),'yadpf_certify.py');
assert(isfile(script),'Place yadpf_certify.py beside yadpf_certify.m.');
cmd=sprintf('%s %s --mat %s --json %s --mode %s --samples %d', ...
    quote_arg(opts.python),quote_arg(script),quote_arg(mat_path),quote_arg(json_path), ...
    opts.mode,opts.samples);
[status,output]=system(cmd);
fprintf('%s',output);
if status~=0 || ~isfile(json_path)
    error('yadpf_certify:VerificationFailed', ...
        'No certificate issued. Python backend failed (status %d).\n%s',status,output);
end
cert=jsondecode(fileread(json_path));
assert(isfield(cert,'certified') && cert.certified,'No valid certificate returned.');
cert.lower_bound=cert.best.lower_bound;
cert.upper_bound=cert.best.upper_bound;
cert.gap_upper=cert.best.gap_upper;
cert.relative_gap_pct=cert.best.relative_gap_pct;
cert.runtime=cert.best.seconds;
cert.nominal_callback_match=true;
cert.artifact_dir='';
if retained, cert.artifact_dir=run_dir; end
fprintf('\n--- YADPF nominal sampled-model certificate ---\n');
fprintf('Certified lower bound  : %s\n',cert.best.lower_decimal);
fprintf('Certified upper bound  : %s\n',cert.best.upper_decimal);
fprintf('Maximum optimality gap : %s\n',cert.best.gap_decimal);
if ~isempty(cert.relative_gap_pct)
    fprintf('Relative gap upper (%%) : %.9g\n',cert.relative_gap_pct);
end
fprintf('Verification time (s)  : %.3f (selected method)\n',cert.runtime);
if retained, fprintf('Proof artifacts        : %s\n',run_dir); end
fprintf('Scope: nominal x0, exact declared sampled model, hard sampled box.\n');
end

function compare(a,b,tol,label)
a=double(a(:)); b=double(b(:));
assert(numel(a)==numel(b) && all(isfinite(a)) && all(isfinite(b)), ...
    'Unexpected %s dimensions or nonfinite values.',label);
assert(all(abs(a-b)<=tol.*max(1,max(abs(a),abs(b)))), ...
    'Declared certificate model disagrees with actual trace: %s.',label);
end

function J=state_cost_numeric(x,M,terminal)
switch M.cost_type
    case 'quadratic'
        z=x-M.x_ref;
        if terminal, J=z.'*M.Qf*z; else, J=z.'*M.Q*z; end
    case 'hill'
        z=M.H*x;
        J=(z^3/(1+z^3)-M.target)^2;
        if terminal, J=M.terminal_weight*J; else, J=M.weight*J; end
end
end

function q=quote_arg(s)
s=char(s);
assert(isrow(s)&&~isempty(s)&&~any(s==char(10)|s==char(13)), ...
    'Invalid executable or file path.');
if ispc
    assert(~any(ismember(s,['"' '%' '!'])), 'Unsupported character in Windows path.');
    q=['"' s '"'];
else
    a=char(39); q=[a strrep(s,a,[a '"' a '"' a]) a];
end
end
