function cert = yadpf_certify_region(dpf,region,model,opts)
% Regional certification v0.2 for a declared affine sampled OCP.
% region = [lower_state_row; upper_state_row], closed box.
% The certified policy chooses one fixed sequence from its initial cell.
% It is NOT the online YADPF feedback tracer.
%
% cert=yadpf_certify_region(dpf,region,model,opts)
% opts.subdivisions=1 (scalar or one count per state); opts.source='centers'
% or 'existing' (one cell, use already traced sequence), opts.mode='reachable'
% or 'box', opts.samples=1025, opts.python='python', opts.output_dir=''.
%
% Solve once; trace each initial-cell center only. No solver changes.
if nargin<3 || isempty(model)
    assert(isfield(dpf,'cert_model'),'Provide model or use yadpf_affine_ocp.');
    model=dpf.cert_model;
end
if nargin<4 || isempty(opts), opts=struct(); end
if ~isfield(opts,'subdivisions'), opts.subdivisions=1; end
if ~isfield(opts,'source'), opts.source='centers'; end
if ~isfield(opts,'mode'), opts.mode='reachable'; end
if ~isfield(opts,'samples'), opts.samples=1025; end
if ~isfield(opts,'max_cells'), opts.max_cells=256; end
if ~isfield(opts,'match_tol'), opts.match_tol=1e-9; end
if ~isfield(opts,'python'), opts.python=getenv('YADPF_PYTHON'); end
if isempty(opts.python), opts.python='python'; end
if ~isfield(opts,'output_dir'), opts.output_dir=''; end
opts.source=validatestring(opts.source,{'centers','existing'});
opts.mode=validatestring(opts.mode,{'reachable','box'});
validateattributes(opts.samples,{'numeric'},{'scalar','integer','>=',2});
validateattributes(opts.max_cells,{'numeric'},{'scalar','integer','positive'});
validateattributes(opts.match_tol,{'numeric'},{'scalar','real','finite','positive'});
assert(~isfield(dpf,'hold_method') || ~strcmpi(dpf.hold_method,'linear'),'Only ZOH supported.');
n=numel(dpf.states); m=numel(dpf.inputs); N=dpf.n_horizon-1;
validateattributes(N,{'numeric'},{'scalar','integer','positive'});
model=yadpf_cert_model(model,n,m);
validateattributes(region,{'numeric'},{'real','finite','size',[2 n]});
region=double(region);
region_lo=region(1,:); region_hi=region(2,:);
lo=double(cellfun(@min,dpf.states(:))); hi=double(cellfun(@max,dpf.states(:)));
assert(all(region_lo>=lo.' & region_hi<=hi.' & region_lo<=region_hi), ...
    'Region must be inside the sampled hard state box.');
ns=double(opts.subdivisions(:).');
if isscalar(ns), ns=repmat(ns,1,n); end
validateattributes(ns,{'numeric'},{'real','finite','vector','numel',n,'integer','positive'});
assert(all(ns(region_lo==region_hi)==1),'Singleton axes require one subdivision.');
C=prod(ns);
assert(isfinite(C)&&C<=opts.max_cells,'Initial partition exceeds opts.max_cells.');
assert(~strcmp(opts.source,'existing')||C==1,'Existing trace requires one initial cell.');
edges=cell(1,n); idx=cell(1,n); ranges=cell(1,n);
for i=1:n
    edges{i}=linspace(region_lo(i),region_hi(i),ns(i)+1);
    % Exact common endpoints; reject collapse due to binary64 rounding.
    if region_lo(i)<region_hi(i)
        assert(all(diff(edges{i})>0),'Collapsed initial subdivision.');
    end
    ranges{i}=1:ns(i);
end
[idx{:}]=ndgrid(ranges{:});
cell_lo=zeros(C,n); cell_hi=zeros(C,n);
for i=1:n
    e=edges{i}; ids=idx{i}(:);
    cell_lo(:,i)=reshape(e(ids),[],1); cell_hi(:,i)=reshape(e(ids+1),[],1);
end
grids=cell(1,m); joint=cell(1,m);
for i=1:m
    validateattributes(dpf.inputs{i},{'numeric'},{'real','finite','vector','nonempty'});
    grids{i}=double(dpf.inputs{i}(:));
end
[joint{:}]=ndgrid(grids{:});
actions=zeros(numel(joint{1}),m);
for i=1:m, actions(:,i)=joint{i}(:); end
ratio=dpf.T_ocp/dpf.T_dyn; r=round(ratio);
assert(isfinite(ratio)&&dpf.T_dyn>0&&dpf.T_ocp>0&&r>=1&& ...
    abs(r-ratio)<1e-10*max(1,ratio),'Invalid sampling ratio.');
traces=zeros(N,m,C);
anchor=zeros(C,n);
for j=1:C
    if strcmp(opts.source,'centers')
        x0=cell_lo(j,:)/2+cell_hi(j,:)/2;
        fprintf('Tracing representative %d/%d...\n',j,C);
        dc=yadpf_trace(dpf,x0);
    else
        dc=dpf;
        assert(isfield(dc,'x_star')&&numel(dc.x_star)==n,'Existing physical trace missing.');
        x0=cellfun(@(v) v(1),dc.x_star);
        x0=reshape(x0,1,[]);
    end
    assert(all(x0>=cell_lo(j,:) & x0<=cell_hi(j,:)),'Trace anchor outside initial cell.');
    anchor(j,:)=x0;
    traces(:,:,j)=check_trace(dc,model,x0,N,r,actions,opts.match_tol);
end
% Use the v0.1 nominal schema for the base model; region.mat carries all
% cell sequences and the exact common box partition as a separate schema.
if isempty(opts.output_dir)
    run_dir=tempname; mkdir(run_dir);
    cleanup=onCleanup(@() rmdir(run_dir,'s')); %#ok<NASGU>
    retained=false;
else
    assert(isfolder(opts.output_dir),'opts.output_dir must exist.');
    run_dir=tempname(char(opts.output_dir)); mkdir(run_dir);
    retained=true;
end
mat_path=fullfile(run_dir,'ocp.mat'); reg_path=fullfile(run_dir,'region.mat');
json_path=fullfile(run_dir,'regional_certificate.json');
payload=model; payload.schema_version=1;
payload.lo=lo; payload.hi=hi; payload.actions=actions;
payload.x0=anchor(1,:).'; payload.trace=traces(:,:,1); payload.N=N;
save(mat_path,'-struct','payload','-v7');
schema_version=1;
save(reg_path,'schema_version','region_lo','region_hi','cell_lo','cell_hi','traces','-v7');
script=fullfile(fileparts(mfilename('fullpath')),'yadpf_certify_region.py');
assert(isfile(script),'Place yadpf_certify_region.py beside this wrapper.');
cmd=sprintf('%s %s --mat %s --region %s --json %s --mode %s --samples %d', ...
    quote_arg(opts.python),quote_arg(script),quote_arg(mat_path),quote_arg(reg_path), ...
    quote_arg(json_path),opts.mode,opts.samples);
[status,output]=system(cmd);
fprintf('%s',output);
if status~=0 || ~isfile(json_path)
    if retained, fprintf('Failed-run inputs retained in %s\n',run_dir); end
    error('yadpf_certify_region:VerificationFailed', ...
        'No complete regional certificate issued (status %d).\n%s',status,output);
end
cert=jsondecode(fileread(json_path));
assert(isfield(cert,'certified')&&cert.certified&&cert.n_cells==C,'Invalid regional result.');
cert.policy=struct('cell_lo',cell_lo,'cell_hi',cell_hi,'traces',traces);
cert.anchor=anchor;
cert.artifact_dir='';
if retained, cert.artifact_dir=run_dir; end
fprintf('\n--- YADPF regional initial-cell sequence certificate ---\n');
fprintf('Initial cells              : %d\n',cert.n_cells);
fprintf('Regional cost lower        : %s\n',cert.lower_decimal);
fprintf('Regional policy cost upper : %s\n',cert.upper_decimal);
fprintf('Uniform optimality gap     : %s\n',cert.gap_decimal);
fprintf('Minimum sampled box slack  : %.12g\n',cert.min_sampled_slack);
fprintf('Verification time (s)      : %.3f\n',cert.seconds);
if retained, fprintf('Proof artifacts            : %s\n',run_dir); end
fprintf('Scope: exact sampled-model initial-cell sequence policy; no online feedback proof.\n');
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
