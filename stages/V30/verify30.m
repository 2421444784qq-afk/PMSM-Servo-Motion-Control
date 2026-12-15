function verify30(out)
load(fullfile(out,'trace.mat'),'t','logs','stats','names','g');
A=logs{1}; B=logs{4}; C=logs{5}; D=logs{6};
assert(all(stats([1 2 5 6 8 9 11],1)<.1) && all(stats([1 2 5 6 8 9 11],3)<.01));
assert(all(abs(stats(3,10:11)-[3 -3])<.01));
assert(all(abs(stats(4,10:11)-[60 -60])<.1));
assert(stats(10,7)>0 && abs(stats(10,11)+3)<.01);
assert(stats(6,2)<stats(5,2) && stats(1,4)<stats(7,4));
assert(abs(stats(1,1)-stats(2,1))<1e-6);
f=figure('Visible','off','Color','w','Position',[50 50 1260 880]);
tiledlayout(3,2,'TileSpacing','compact');
nexttile; plot(t,A(:,1),'--',t,A(:,11)*g(12)); title('100 mm S-curve'); ylabel('Position (mm)'); legend('Target','Actual'); grid on;
nexttile; plot(t,1000*A(:,31),t,1000*logs{7}(:,31)); title('Current-loop decoupling'); ylabel('Position error (um)'); legend('On','Off'); grid on;
nexttile; plot(t,A(:,16:18)); xlim([.13 .19]); title('Phase currents during acceleration'); ylabel('Current (A)'); legend('a','b','c'); grid on;
nexttile; plot(t,A(:,[12 13 20])); title('Rotor frame'); ylabel('Current (A)'); legend('id','iq','iq ref'); grid on;
nexttile; plot(t,B(:,1),'--',t,B(:,10)); title('Speed reversal'); ylabel('Speed (rad/s)'); xlabel('Time (s)'); grid on;
nexttile; plot(t,1000*C(:,31),t,1000*D(:,31)); xlim([.39 .49]); title('Load step 0.08 N m'); legend('DOB off','DOB on'); ylabel('Error (um)'); xlabel('Time (s)'); grid on;
print(f,fullfile(out,'comparison.png'),'-dpng','-r150'); close(f);
disp('V3.0 PASS');
end
