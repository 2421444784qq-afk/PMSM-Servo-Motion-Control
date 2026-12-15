function out=run_v12()
base=fileparts(mfilename('fullpath')); out=tempname(base); mkdir(out);
diary(fullfile(out,'run.log')); guard=onCleanup(@()diary('off'));
fprintf('Results %s\n',out);
p=servo_config(); t=(0:12000)'*p.T;
g=[p.k p.T p.U p.I p.W p.mm p.Nv p.Np p.J p.B p.Kt];
names={'trap','scurve','reverse','short','load','Jplus30','Jminus30'};
modes={'feedback','velocity','dual'};
dist=[100 100 -100 1 100 100 100]; ratios=[1 1 1 1 1 1.3 0.7];
m=build12(p,out);
stats=zeros(21,8); keys=cell(21,1); errors=zeros(numel(t),3,7);
for k=1:7
    kind='scurve'; if k==1, kind='trap'; end
    [q,tf]=trajectory(kind,dist(k),t,p);
    loadNm=zeros(size(t)); if k==5, loadNm(t>=0.4)=0.08; end
    stim=[t q(:,1:3) loadNm];
    % Keep controller fixed. Change plant inertia only.
    J=p.J*ratios(k);
    M=expm(p.T*[-p.R/p.L -p.Ke/p.L 0 1/p.L 0;p.Kt/J -p.B/J 0 0 -1/J;0 1 0 0 0;zeros(2,5)]);
    A=M(1:3,1:3); B=M(1:3,4:5);
    for mode=0:2
        idx=3*(k-1)+mode+1; key=[names{k} '_' modes{mode+1}]; keys{idx}=key;
        clear controller12
        x=zeros(3,1); y=zeros(numel(t),6);
        for j=1:numel(t)
            [u,ir,wr]=controller12(q(j,1),mode,x(1),x(2),x(3),g,q(j,2),q(j,3));
            y(j,:)=[x' u ir wr]; x=A*x+B*[u;loadNm(j)];
        end
        in=Simulink.SimulationInput(m);
        in=in.setVariable('stim',stim,'Workspace',m);
        in=in.setVariable('loopMode',mode,'Workspace',m);
        in=in.setVariable('axisA',A,'Workspace',m);
        in=in.setVariable('axisB',B,'Workspace',m);
        res=sim(in); z=res.get('axisLog');
        assert(isequal(size(z),size(y)));
        delta=max(abs(z(:)-y(:))); assert(delta<1e-6);
        pos=z(:,3)*p.mm; e=q(:,1)-pos; errors(:,mode+1,k)=e;
        stats(idx,:)=[sqrt(mean(e(t<=tf).^2)) max(abs(e)) max(abs(e(t>=1.15))) max(abs(z(:,1))) max(abs(z(:,4))) max(abs(z(:,5))) max(abs(z(:,6))) delta];
        fprintf('%s RMSE %.8g peak %.8g delta %.4g\n',key,stats(idx,1),stats(idx,2),delta);
        assert(all(isfinite(z(:))) && stats(idx,3)<.01 && all(stats(idx,4:7)<=[p.I p.U p.I p.W]+1e-8));
        if mode==2, assert(stats(idx,1)<.1 && stats(idx,2)<.1 && stats(idx,1)<stats(idx-2,1)); end
        tab=array2table([stim pos e z],'VariableNames',{'t_s','ref_mm','v_mm_s','a_mm_s2','load_Nm','pos_mm','err_mm','i_A','w_rad_s','theta_rad','u_V','ir_A','wr_rad_s'});
        writetable(tab,fullfile(out,[key '.csv']));
    end
end
close_system(m,0);
S=array2table(stats,'VariableNames',{'RMSE_mm','peak_mm','last50ms_mm','peak_A','peak_V','peakRef_A','peakRef_rad_s','maxDelta'},'RowNames',keys);
writetable(S,fullfile(out,'metrics.csv'),'WriteRowNames',true);
ref=readtable(fullfile(base,'v11_metrics.csv'));
assert(max(abs(stats(1:3:13,1:2)-ref{5:9,{'motionRMSE_mm','peakError_mm'}}),[],'all')<1e-7);
save(fullfile(out,'errors.mat'),'t','errors','names','modes','stats');
f=figure('Visible','off','Position',[50 50 1150 720],'Color','w');
tiledlayout(2,2,'TileSpacing','compact');
nexttile; plot(t,errors(:,:,2),'LineWidth',1.4); grid on; title('100 mm S-curve'); ylabel('Error (mm)'); legend(modes,'Location','best');
nexttile; plot(t,1000*errors(:,2:3,2),'LineWidth',1.4); grid on; title('S-curve / feedforward'); ylabel('Error (um)'); legend(modes(2:3));
nexttile; plot(t,1000*squeeze(errors(:,3,[2 5 6 7])),'LineWidth',1.2); grid on; title('Dual feedforward / robustness'); legend(names([2 5 6 7])); xlabel('Time (s)'); ylabel('Error (um)');
nexttile; bar(reshape(stats(:,1),3,[])'); set(gca,'YScale','log','XTick',1:7,'XTickLabel',names); xtickangle(25); grid on; title('Motion RMSE / log scale'); ylabel('mm'); legend(modes);
print(f,fullfile(out,'comparison.png'),'-dpng','-r150'); close(f);
disp('V1.2 PASS: 21 simulations and V1.1 baseline checks');
end
