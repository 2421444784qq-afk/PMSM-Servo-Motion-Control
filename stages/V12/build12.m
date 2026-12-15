function m=build12(p,out)
% Build a standalone SLX with a default 100 mm S-curve in model workspace.
m='ServoAxis_V12';
assert(~bdIsLoaded(m),'Close the previous ServoAxis_V12 model before rebuilding.');
new_system(m);
set_param(m,'SolverType','Fixed-step','Solver','FixedStepDiscrete',...
    'FixedStep',num2str(p.T,16),'StopTime','1.2','ReturnWorkspaceOutputs','on');
t=(0:p.T:1.2)'; q=trajectory('scurve',100,t,p);
ws=get_param(m,'ModelWorkspace');
assignin(ws,'stim',[t q(:,1:3) zeros(size(t))]);
assignin(ws,'loopMode',2);
assignin(ws,'axisA',p.Ad); assignin(ws,'axisB',p.Bd);
add_block('simulink/Sources/From Workspace',[m '/Command and load'],...
    'VariableName','stim','Interpolate','on','OutputAfterFinalValue','Holding final value','SampleTime',num2str(p.T),'Position',[30 45 155 80]);
add_block('simulink/Signal Routing/Demux',[m '/Input split'],'Outputs','4','Position',[185 40 190 95]);
add_block('simulink/Sources/Constant',[m '/Mode'],'Value','loopMode','Position',[215 115 260 145]);
add_block('simulink/Sources/Constant',[m '/Gains and limits'],'Value',mat2str([p.k p.T p.U p.I p.W p.mm p.Nv p.Np p.J p.B p.Kt],17),'Position',[180 286 290 320]);
b=[m '/Cascade'];
add_block('simulink/User-Defined Functions/MATLAB Function',b,'Position',[365 45 535 300]);
root=sfroot; chart=root.find('-isa','Stateflow.EMChart','Path',b);
chart.Script=fileread(fullfile(fileparts(mfilename('fullpath')),'controller12.m'));
add_block('simulink/Signal Routing/Mux',[m '/Plant inputs'],'Inputs','2','Position',[615 55 620 115]);
add_block('simulink/Discrete/Discrete State-Space',[m '/DC motor'],...
    'A','axisA','B','axisB','C','eye(3)','D','zeros(3,2)',...
    'SampleTime',num2str(p.T),'Position',[680 55 805 115]);
add_block('simulink/Signal Routing/Demux',[m '/Feedback'],'Outputs','3','Position',[865 45 870 140]);
add_block('simulink/Signal Routing/Mux',[m '/Signals'],'Inputs','6','Position',[990 40 995 290]);
add_block('simulink/Sinks/To Workspace',[m '/Log'],'VariableName','axisLog','SaveFormat','Array','MaxDataPoints','inf','Position',[1040 140 1145 180]);
add_block('simulink/Sinks/Scope',[m '/Scope'],'Position',[1060 230 1100 265]);
wire=@(a,b)add_line(m,a,b,'autorouting','on');
wire('Command and load/1','Input split/1');
wire('Input split/1','Cascade/1'); wire('Mode/1','Cascade/2');
wire('Gains and limits/1','Cascade/6');
wire('Cascade/1','Plant inputs/1'); wire('Input split/4','Plant inputs/2');
wire('Input split/2','Cascade/7'); wire('Input split/3','Cascade/8');
wire('Plant inputs/1','DC motor/1'); wire('DC motor/1','Feedback/1');
for k=1:3
    wire(sprintf('Feedback/%d',k),sprintf('Cascade/%d',k+2));
    wire(sprintf('Feedback/%d',k),sprintf('Signals/%d',k));
    wire(sprintf('Cascade/%d',k),sprintf('Signals/%d',k+3));
end
wire('Signals/1','Log/1'); wire('Signals/1','Scope/1');
save_system(m,fullfile(out,[m '.slx']));
end
