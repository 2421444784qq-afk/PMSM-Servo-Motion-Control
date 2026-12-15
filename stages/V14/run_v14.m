function out=run_v14()
base=fileparts(mfilename('fullpath')); out=tempname(base); mkdir(out);
diary(fullfile(out,'run.log')); guard=onCleanup(@()diary('off'));
fprintf('Results %s\n',out);
p=servo_config(); n=(0:80000)'; t=n*p.T; N=numel(t); rng(14);
q=trajectory('scurve',100,mod(n,10000)*p.T,p);
rev=mod(floor(n/10000),2)==1;
q(rev,1)=100-q(rev,1); q(rev,2:3)=-q(rev,2:3);
names={'pulse','sine','switchJB','combined','noisy','nominal','negative'};
modes={'off','on'}; M0=[p.Ad p.Bd];
J=p.J*1.3; B=p.B*1.5;
M=expm(p.T*[-p.R/p.L -p.Ke/p.L 0 1/p.L 0;p.Kt/J -B/J 0 0 -1/J;0 1 0 0 0;zeros(2,5)]);
M1=M(1:3,:);
S=zeros(14,10); keys=cell(14,1); E=zeros(N,14); obs=E; loads=zeros(N,7);
active=n>=34000; gate=active & n<38000; tail=n>=60000;
for k=1:7
    noise=zeros(N,2); torque=zeros(N,1);
    if ismember(k,[1 4 5 7]), torque(gate)=0.08; end
    if k==7, torque=-torque; end
    if k==2, torque(active)=0.06*sin(2*pi*5*(t(active)-3.4)); end
    if k==5, noise=randn(N,2).*[0.005 0.02]; end
    loads(:,k)=torque; stim=[t q(:,1:3) noise torque double(active & ismember(k,[3 4]))];
    if k==1, m=build14(out,p,stim,M0,M1); end
    for mode=0:1
        id=2*k-1+mode; keys{id}=[names{k} '_' modes{mode+1}];
        in=Simulink.SimulationInput(m);
        in=in.setVariable('cmdData',stim(:,1:6),'Workspace',m);
        in=in.setVariable('plantData',stim(:,[1 7 8]),'Workspace',m);
        in=in.setVariable('dobOn',mode,'Workspace',m);
        res=sim(in); z=squeeze(res.get('axisLog')); if size(z,1)==12, z=z'; end
        assert(isequal(size(z),[N 12]) && all(isfinite(z(:))));
        e=q(:,1)-z(:,10)*p.mm; E(:,id)=e; obs(:,id)=z(:,11);
        win=gate;
        if k==2 || k==6, win=active; elseif k==3, win=active & ~tail; end
        recover=NaN;
        if ismember(k,[1 4 5 7])
            last=find(gate & abs(e)>0.001,1,'last');
            if isempty(last), recover=0; elseif n(last)<37999, recover=(n(last)+1-34000)*p.T*1000; end
        end
        S(id,:)=[max(abs(e(win))) sqrt(mean(e(win).^2)) recover max(abs(z(:,8))) max(abs(z(:,1))) sqrt(mean(z(win,8).^2)) max(abs(e(active))) sqrt(mean(e(tail).^2)) max(abs(z(:,12))) sqrt(mean((torque(win)-z(win,11)).^2))];
        fprintf('%s peak %.8g rmse %.8g recover_ms %.5g peak_A %.5g\n',keys{id},S(id,1:4));
        assert(all(S(id,4:5)<=[p.I p.U]+1e-8) && max(abs(z(:,2)))<=p.I && max(abs(z(:,3)))<=p.W && S(id,9)<=3.000001);
        if mode==0, assert(S(id,9)==0); end
        tab=array2table([t q(:,1) e torque z(:,[11 12 8 1 4 5])],'VariableNames',{'time_s','target_mm','err_mm','load_Nm','DOB_Nm','comp_A','i_A','u_V','Jhat','Bhat'});
        writetable(tab,fullfile(out,[keys{id} '.csv']));
    end
end
close_system(m,0);
tbl=array2table(S,'VariableNames',{'peak_mm','RMSE_mm','recover_ms','peak_A','peak_V','rms_A','fullPeak_mm','tailRMSE_mm','maxComp_A','obsVsLoadRMSE_Nm'},'RowNames',keys);
writetable(tbl,fullfile(out,'metrics.csv'),'WriteRowNames',true);
save(fullfile(out,'trace.mat'),'t','E','obs','loads','S','keys');
verify_v14(out);
end
