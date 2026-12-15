function verify_v14(out)
% Re-check previously captured data without running the motor twice.
base=fileparts(mfilename('fullpath'));
load(fullfile(out,'trace.mat'),'t','E','obs','loads','S','keys');
assert(isequal(size(E),[80001 14]) && all(isfinite(E(:))));
gate=t>=3.4 & t<3.8;
for j=1:14
    win=gate;
    if ismember(j,[3 4 11 12]), win=t>=3.4; elseif ismember(j,[5 6]), win=t>=3.4 & t<6; end
    assert(abs(max(abs(E(win,j)))-S(j,1))<1e-10);
    assert(abs(sqrt(mean(E(win,j).^2))-S(j,2))<1e-10);
end
lastBad=find(gate & abs(E(:,2))>.001,1,"last");
if isempty(lastBad), tr=0; else, tr=(lastBad-34000)*0.1; end
assert(abs(tr-S(2,3))<1e-8);
ref=readtable(fullfile(base,'baseline13.csv'));
assert(abs(S(5,8)-ref.RMSE_mm(2))<1e-8 && abs(S(11,8)-ref.RMSE_mm(8))<1e-8);
assert(all(S([2 4 6 8 10 14],2)<S([1 3 5 7 9 13],2)));
% A trace outside the band at the last loaded sample is right-censored.
baselineTime=S(1,3);
if isnan(baselineTime)
    assert(abs(E(find(gate,1,'last'),1))>0.001);
    baselineTime=400;
end
assert(S(2,1)<S(1,1) && isfinite(S(2,3)) && S(2,3)<baselineTime && S(12,1)<0.001);
f=figure('Visible','off','Color','w','Position',[50 50 1180 740]);
tiledlayout(2,2,'TileSpacing','compact');
for k=[1 2 3]
    nexttile; plot(t,1000*E(:,[2*k-1 2*k]),'LineWidth',1.3); grid on;
    limits=[3.395 3.49;3.4 4.2;3.39 4.45]; xlim(limits(k,:));
    labels={'0.08 N m load step','5 Hz sinusoidal load','Inertia +30%, friction +50%'};
    title(labels{k}); xlabel('Time (s)'); ylabel('Error (um)'); legend('DOB off','DOB on');
end
nexttile; plot(t,loads(:,1),'--',t,obs(:,2),'LineWidth',1.4); xlim([3.38 3.84]); grid on;
xlabel('Time (s)'); ylabel('Torque (N m)'); title('Equivalent disturbance'); legend('External load','DOB estimate');
print(f,fullfile(out,'comparison.png'),'-dpng','-r150'); close(f);
disp('V1.4 PASS');
end
