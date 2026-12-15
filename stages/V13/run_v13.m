function out=run_v13()
base=fileparts(mfilename('fullpath')); out=tempname(base); mkdir(out);
diary(fullfile(out,'run.log')); guard=onCleanup(@()diary('off'));
fprintf('Results %s\n',out);
p=servo_config(); t=(0:80000)'*p.T; N=numel(t); rng(13);
q=trajectory('scurve',100,mod((0:N-1)',10000)*p.T,p);
rev=mod(floor((0:N-1)'/10000),2)==1;
q(rev,1)=100-q(rev,1); q(rev,2:3)=-q(rev,2:3);
names={'both','inertia','friction','nominal','noisy'};
ratios=[1.3 1.5;0.7 1;1 0.65;1 1;1.3 1.5];
M0=[p.Ad p.Bd]; rows=zeros(10,11); keys=cell(10,1);
modes={'fixed','adaptive'};
clear identify13
for n=1:10001
    [j0,b0,~,valid]=identify13(0,0,p.T,p.Kt,p.J,p.B);
    assert(j0==p.J && b0==p.B && valid==0);
end
disp('Standstill freeze passed');
for k=1:5
    J=p.J*ratios(k,1); B=p.B*ratios(k,2);
    M=expm(p.T*[-p.R/p.L -p.Ke/p.L 0 1/p.L 0;p.Kt/J -B/J 0 0 -1/J;0 1 0 0 0;zeros(2,5)]);
    M1=M(1:3,:);
    noise=zeros(N,2); torque=zeros(N,1);
    if k==5, noise=randn(N,2).*[0.005 0.02]; torque(:)=0.03; end
    stim=[t q(:,1:3) noise torque double(t>=3.4)];
    if k==1, m=build13(out,p,stim,M0,M1); end
    for mode=0:1
        id=2*k-1+mode; keys{id}=[names{k} '_' modes{mode+1}];
        in=Simulink.SimulationInput(m);
        in=in.setVariable('cmdData',stim(:,1:6),'Workspace',m);
        in=in.setVariable('plantData',stim(:,[1 7 8]),'Workspace',m);
        in=in.setVariable('after',M1,'Workspace',m);
        in=in.setVariable('adaptive',mode,'Workspace',m);
        res=sim(in); z=squeeze(res.get('axisLog')); if size(z,1)==10, z=z'; end
        assert(isequal(size(z),[N 10]) && all(isfinite(z(:))));
        err=q(:,1)-z(:,10)*p.mm; tail=t>=6; mid=t>=3.4 & t<6;
        % Independent batch fit on last 2 s with measured signals and unknown torque offset.
        im=z(:,8)+noise(:,1); wm=z(:,9)+noise(:,2);
        F=cumtrapz(t,[im wm]); ix=60001:100:N;
        h=diff(F(ix,:))/0.01;
        X=[diff(wm(ix))/0.01 h(:,2) ones(numel(ix)-1,1)];
        ls=X\(p.Kt*h(:,1));
        pct=100*abs(z(:,4:5)./[J B]-1);
        lastBad=find(t>=3.4 & any(pct>5,2),1,'last');
        ts=0; if ~isempty(lastBad), ts=t(lastBad)+p.T-3.4; end
        rows(id,:)=[z(end,4:5) max(pct(tail,:),[],1) ls(1:2)' ts sqrt(mean(err(tail).^2)) max(abs(err(mid))) max(abs(z(:,8))) max(abs(z(:,1)))];
        fprintf('%s J %.7g B %.7g max errors %.4g%% %.4g%% RMSE %.7g\n',keys{id},rows(id,[1:4 8]));
        assert(all(rows(id,3:4)<5) && all(abs(ls(1:2)./[J;B]-1)<.05));
        assert(max(abs(z(:,1)))<=p.U && max(abs(z(:,2)))<=p.I && max(abs(z(:,8)))<=p.I && max(abs(z(:,3)))<=p.W);
        if mode==1 && k~=4, assert(rows(id,8)<rows(id-1,8)); end
        samples=1:100:N;
        tab=array2table([t(samples) z(samples,4:7) err(samples) im(samples) wm(samples)],'VariableNames',{'t_s','Jhat','Bhat','bias_Nm','ready','error_mm','i_A','w_rad_s'});
        writetable(tab,fullfile(out,[keys{id} '.csv']));
        if k==1
            E(:,mode+1)=err;
            if mode==1, est=z(:,4:5); end
        end
    end
end
close_system(m,0);
S=array2table(rows,'VariableNames',{'Jhat','Bhat','JmaxPct','BmaxPct','Jls','Bls','settle5_s','RMSE_mm','transientPeak_mm','peak_A','peak_V'},'RowNames',keys);
writetable(S,fullfile(out,'metrics.csv'),'WriteRowNames',true);
save(fullfile(out,'trace.mat'),'t','E','est','rows','names');
f=figure('Visible','off','Color','w','Position',[50 50 1100 750]);
tiledlayout(2,2,'TileSpacing','compact');
for j=1:2
    nexttile; nominal=[p.J p.B]; plot(t,1+(ratios(1,j)-1)*(t>=3.4),'--',t,est(:,j)/nominal(j),'LineWidth',1.6);
    grid on; labels={'Inertia J / nominal','Viscous friction B / nominal'}; title(labels{j}); xlabel('Time (s)'); legend('Plant','Online estimate','Location','best');
end
nexttile; plot(t,1000*E); grid on; ylabel('Error (um)'); xlabel('Time (s)'); title('Combined parameter step at 3.4 s'); legend(modes);
nexttile; bar(1000*reshape(rows(:,8),2,[])'); set(gca,'XTick',1:5,'XTickLabel',names); xtickangle(20); ylabel('RMSE (um)'); title('Final two cycles'); legend(modes); grid on;
print(f,fullfile(out,'comparison.png'),'-dpng','-r150'); close(f);
disp('V1.3 PASS');
end
