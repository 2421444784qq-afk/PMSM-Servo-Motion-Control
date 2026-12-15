function m=build30(out,g,command,dist,opts)
m='ServoAxis_V30'; assert(~bdIsLoaded(m),'Close ServoAxis_V30 first.');
new_system(m);
set_param(m,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','0.0001','StopTime','1.2','ReturnWorkspaceOutputs','on');
ws=get_param(m,'ModelWorkspace');
assignin(ws,'motionRef',command); assignin(ws,'mechanics',dist);
assignin(ws,'options30',opts); assignin(ws,'params30',g);
for item={'motionRef','mechanics'}
    name=item{1}; x=255+805*strcmp(name,'mechanics');
    add_block('simulink/Sources/From Workspace',[m '/' name],'VariableName',name,'SampleTime','0.0001','Interpolate','on','OutputAfterFinalValue','Holding final value','Position',[x 32 x+105 64]);
end
for item={'params30','options30'}
    name=item{1}; y=340+70*strcmp(name,'options30');
    add_block('simulink/Sources/Constant',[m '/' name],'Value',name,'Position',[35 y 140 y+32]);
end
base=fileparts(mfilename('fullpath')); root=sfroot;
names={'Clarke and Park','Position Speed DOB','dq PI decoupling','Inverse Park SVPWM','Bridge and PMSM','Trace'};
src={'sense30','outer30','foc30','pwm30','plant30','record30'};
for k=1:6
    b=[m '/' names{k}]; code=fileread(fullfile(base,[src{k} '.m']));
    if k==2, code=[code newline fileread(fullfile(base,'identify13.m')) newline fileread(fullfile(base,'dob14.m'))]; end
    x=75+245*(k-1); pos=[x 130 x+166 262];
    if k==6, pos=[940 435 1040 600]; end
    add_block('simulink/User-Defined Functions/MATLAB Function',b,'Position',pos);
    ch=root.find('-isa','Stateflow.EMChart','Path',b); ch.Script=code;
end
add_block('simulink/Discrete/Unit Delay',[m '/State'],'InitialCondition','[0;0;0;0]','SampleTime','0.0001','Position',[770 32 830 72],'Orientation','left');
add_block('simulink/Sinks/To Workspace',[m '/Results'],'VariableName','axisLog','SaveFormat','Array','MaxDataPoints','inf','Position',[1120 496 1240 532]);
wire=@(a,b)add_line(m,[a '/1'],b,'autorouting','on');
wire(names{5},'State/1');
inputs={{'State','params30','options30'},{names{1},'motionRef','params30','options30'},{names{1},names{2},'params30','options30'},{names{3},names{1},'params30'},{'State',names{4},'mechanics','params30'},{'State',names{1},names{2},names{3},names{4}}};
for k=1:6
    for j=1:numel(inputs{k}), wire(inputs{k}{j},sprintf('%s/%d',names{k},j)); end
end
wire('Trace','Results/1');
save_system(m,fullfile(out,[m '.slx']));
end
