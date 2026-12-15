function out=run_v30()
base=fileparts(mfilename('fullpath')); out=tempname(base); mkdir(out);
diary(fullfile(out,'run.log')); guard=onCleanup(@()diary('off'));
fprintf('Results %s\n',out);
[g,p]=config30(); n=(0:12000)'; t=n*g(1); N=numel(t);
names={'forward','reverse','lockedIq','speedRev','loadOff','loadOn','noDecouple','encoder20','mismatch','satRecovery','trap'};
stats=nan(numel(names),11); logs=cell(size(names));
for k=1:numel(names)
    opt=[3 0 0 0 1]; h=g; q=trajectory('scurve',100,t,p); cmd=q(:,1:3);
    d=[zeros(N,1) ones(N,2) zeros(N,1)];
    switch k
        case 2, cmd=-cmd;
        case {3,10}
            opt(1)=1; d(:,4)=1;
            cmd=zeros(N,3); cmd(:,1)=3*(n>=200)-6*(n>=6000);
            if k==10, h(9)=6; cmd(n>=200 & n<6000,1)=7; end
        case 4
            opt(1)=2; cmd=zeros(N,3); cmd(:,1)=60*(n>=200)-120*(n>=6000);
        case {5,6}
            opt(2)=k==6; d(n>=4000 & n<7000,1)=0.08;
        case 7, opt(5)=0;
        case 8, opt(4)=2^20;
        case 9
            opt(2:3)=1; d(n>=4000,2:3)=repmat([1.3 1.5],sum(n>=4000),1);
        case 11
            q=trajectory('trap',100,t,p); cmd=q(:,1:3);
    end
    if k==1, m=build30(out,h,[t cmd],[t d],opt); end
    in=Simulink.SimulationInput(m);
    in=in.setVariable('motionRef',[t cmd],'Workspace',m);
    in=in.setVariable('mechanics',[t d],'Workspace',m);
    in=in.setVariable('options30',opt,'Workspace',m);
    in=in.setVariable('params30',h,'Workspace',m);
    res=sim(in); z=squeeze(res.get('axisLog')); if size(z,1)==23, z=z'; end
    assert(isequal(size(z),[N 23]) && all(isfinite(z(:))));
    e=cmd(:,1)-z(:,4)*g(12); v=hypot(z(:,18),z(:,19)); amps=hypot(z(:,1),z(:,2));
    tq=g(8)*(-sin(g(4)*z(:,4)).*z(:,1)+cos(g(4)*z(:,4)).*z(:,2));
    assert(max(abs(sum(z(:,9:11),2)))<1e-10 && max(abs(amps-hypot(z(:,5),z(:,6))))<1e-9);
    assert(max(v)<=h(9)/sqrt(3)+1e-8 && all(z(:,21:23)>=0 & z(:,21:23)<=1,'all') && max(abs(z(:,13)))<=g(10));
    if opt(1)==3
        win=n<=8000; if k==11, win=n<=7000; end
        if ismember(k,[5 6 9]), win=n>=4000 & n<8000; end
        stats(k,1:3)=[sqrt(mean(e(win).^2)) max(abs(e(win))) max(abs(e(n>=11500)))];
    else
        e(:)=NaN;
        sig=z(:,6); if k==4, sig=z(:,3); end
        stats(k,10:11)=[mean(sig(n>=5500 & n<6000)) mean(sig(n>=11500))];
    end
    stats(k,4:9)=[max(abs(z(:,5))) max(amps) max(v) sum(z(:,20)<1-1e-9) max(abs(tq)) sqrt(mean((z(:,6)-z(:,13)).^2))];
    fprintf('%s RMSE %.7g peak %.7g end %.5g id %.5g I %.5g sat %g plateaus %.5g %.5g\n',names{k},stats(k,[1:5 7 10 11]));
    logs{k}=[cmd d z e tq];
    fields={'t_s','command','v_mm_s','a_mm_s2','load_Nm','Jratio','Bratio','lock','alpha','beta','w','theta','id','iq','wMeasured','thetaMeasured','ia','ib','ic','idRef','iqRef','wRef','DOB','Jhat','Bhat','vd','vq','scale','da','db','dc','err_mm','torque_Nm'};
    writetable(array2table([t logs{k}],'VariableNames',fields),fullfile(out,[names{k} '.csv']));
end
close_system(m,0);
tbl=array2table(stats,'VariableNames',{'RMSE_mm','peak_mm','end50ms_mm','peakId_A','peakI_A','peakV_V','satTicks','peakTorque_Nm','iqRMSE_A','plateau1','plateau2'},'RowNames',names);
writetable(tbl,fullfile(out,'metrics.csv'),'WriteRowNames',true);
save(fullfile(out,'trace.mat'),'t','logs','stats','names','g');
verify30(out);
end
