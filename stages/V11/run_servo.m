function out=run_servo(useSL)
% run_servo(false) runs the MATLAB-only suite.
if nargin==0, useSL=true; end
base=fileparts(mfilename('fullpath'));
out=tempname(base); mkdir(out);
fprintf('Results: %s\n',out);
diary(fullfile(out,'run.log')); guard=onCleanup(@()diary('off'));
disp(version); disp(computer); ver
sl=~isempty(ver('simulink')) && license('test','Simulink');
fprintf('Simulink available: %d\n',sl);
p=servo_config(); t=(0:12000)'*p.T;
for kind={'trap','scurve'}
    for d=[-100 -45 -0.2 0 1 20 50 100]
        [q,tf]=trajectory(kind{1},d,t,p);
        assert(abs(q(end,1)-d)<1e-8 && all(diff(q(:,1))*sign(d)>=-1e-8));
        assert(all(max(abs(q(:,2:4)),[],1)<=[p.Vmax p.Amax p.Jmax]+1e-7));
        assert(tf<t(end) && all(q(end,2:4)==0));
    end
end
names={'open','current','speed','step','trap','scurve','reverse','short','load'};
modes=[0 1 2 3 3 3 3 3 3]; targets=[6 1 60 10 100 100 -100 1 100];
stats=zeros(numel(names),6); data=cell(size(names)); inputs=cell(size(names));
for k=1:numel(names)
    d=targets(k); mode=modes(k); loadNm=zeros(size(t));
    if k<=4
        cmd=d*double(t>=0.02); tf=0.02;
    else
        kind='scurve'; if k==5, kind='trap'; end
        [q,tf]=trajectory(kind,d,t,p); cmd=q(:,1);
        writematrix([t q],fullfile(out,[names{k} '_profile.csv']));
        if k==9, loadNm(t>=0.4)=0.08; end
    end
    inputs{k}=[t cmd loadNm]; clear controller
    x=zeros(3,1); y=zeros(numel(t),6);
    g=[p.k p.T p.U p.I p.W p.mm p.Nv p.Np];
    for j=1:numel(t)
        [u,ir,wr]=controller(cmd(j),mode,x(1),x(2),x(3),g);
        y(j,:)=[x' u ir wr]; x=p.Ad*x+p.Bd*[u;loadNm(j)];
    end
    data{k}=y; pos=y(:,3)*p.mm; e=cmd-pos;
    assert(all(isfinite(y(:))) && max(abs(y(:,4)))<=p.U && max(abs(y(:,5)))<=p.I);
    if k==1, assert(abs(y(end,2)-6/(p.Ke+p.R*p.B/p.Kt))<0.01); end
    if k==2, assert(abs(y(1201,1)-1)<0.01); end
    if k==3, assert(abs(y(end,2)-60)<0.01); end
    stats(k,:)=[tf max(abs(y(:,1))) max(abs(y(:,4))) NaN NaN NaN];
    if mode==3
        stats(k,4:6)=[sqrt(mean(e(t<=tf).^2)) max(abs(e)) abs(e(end))];
        if k==4, stats(k,4)=NaN; end
        assert(max(abs(e(t>=1.15)))<0.01);
    end
    tab=array2table([t cmd loadNm y pos],'VariableNames',{'time_s','command','load_Nm','i_A','w_rad_s','theta_rad','u_V','iRef_A','wRef_rad_s','pos_mm'});
    writetable(tab,fullfile(out,[names{k} '.csv']));
end
S=array2table(stats,'VariableNames',{'refEnd_s','peak_A','peak_V','motionRMSE_mm','peakError_mm','finalError_mm'},'RowNames',names);
disp(S); writetable(S,fullfile(out,'metrics.csv'),'WriteRowNames',true);
f=figure('Visible','off','Position',[80 80 1100 770]);
for k=5:6
    y=data{k}; cmd=inputs{k}(:,2); pos=y(:,3)*p.mm;
    subplot(3,2,k-4); plot(t,cmd,'--',t,pos); title(names{k}); ylabel('Position (mm)'); legend('Target','Actual'); grid on
    subplot(3,2,k-2); plot(t,cmd-pos); ylabel('Error (mm)'); grid on
    subplot(3,2,k); plot(t,y(:,1)); ylabel('Current (A)'); xlabel('Time (s)'); grid on
end
print(f,fullfile(out,'tracking.png'),'-dpng','-r150'); close(f);
disp('MATLAB suite passed');
if ~useSL || ~sl, disp('Simulink suite SKIPPED'); return; end
m=build_servo(p,out);
for k=1:numel(names)
    in=Simulink.SimulationInput(m);
    in=in.setVariable('stim',inputs{k},'Workspace',m);
    in=in.setVariable('loopMode',modes(k),'Workspace',m);
    res=sim(in); z=res.get('axisLog');
    assert(isequal(size(z),size(data{k})));
    err=max(abs(z(:)-reshape(data{k},[],1)));
    fprintf('%s max difference %.4g\n',names{k},err);
    assert(err<1e-6);
end
close_system(m,0); disp('Simulink suite passed');
end
