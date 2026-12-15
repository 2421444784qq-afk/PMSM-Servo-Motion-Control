function m=build13(out,p,stim,M0,M1)
m='ServoAxis_V13'; assert(~bdIsLoaded(m),'Close ServoAxis_V13 before rebuilding.');
new_system(m);
set_param(m,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','0.0001','StopTime','8','ReturnWorkspaceOutputs','on');
ws=get_param(m,'ModelWorkspace');
assignin(ws,'cmdData',stim(:,1:6)); assignin(ws,'plantData',stim(:,[1 7 8]));
assignin(ws,'adaptive',1); assignin(ws,'before',M0); assignin(ws,'after',M1);
g=[p.k p.T p.U p.I p.W p.mm p.Nv p.Np p.J p.B p.Kt];
assignin(ws,'gains',g);
for item={'cmdData','plantData'}
    name=item{1}; x=25+580*strcmp(name,'plantData');
    add_block('simulink/Sources/From Workspace',[m '/' name],'VariableName',name,'SampleTime','0.0001','Interpolate','on','OutputAfterFinalValue','Holding final value','Position',[x 150 x+115 180]);
end
for item={'gains','adaptive','before','after'}
    name=item{1}; x=25+580*ismember(string(name),["before","after"]); y=215+60*ismember(string(name),["adaptive","after"]);
    add_block('simulink/Sources/Constant',[m '/' name],'Value',name,'Position',[x y x+115 y+30]);
end
base=fileparts(mfilename('fullpath')); root=sfroot;
for k=1:2
    if k==1
        b=[m '/Online RLS and cascade']; code=[fileread(fullfile(base,'axis13.m')) newline fileread(fullfile(base,'identify13.m')) newline fileread(fullfile(base,'controller12.m'))];
        pos=[235 80 430 300];
    else
        b=[m '/Switched DC motor']; code=fileread(fullfile(base,'motor13.m')); pos=[805 80 975 300];
    end
    add_block('simulink/User-Defined Functions/MATLAB Function',b,'Position',pos);
    ch=root.find('-isa','Stateflow.EMChart','Path',b); ch.Script=code;
end
add_block('simulink/Discrete/Unit Delay',[m '/State'],'InitialCondition','[0;0;0]','SampleTime','0.0001','Position',[1030 160 1090 220]);
add_block('simulink/Sinks/To Workspace',[m '/Results'],'VariableName','axisLog','SaveFormat','Array','MaxDataPoints','inf','Position',[520 370 650 410]);
wire=@(a,b)add_line(m,a,b,'autorouting','on');
wire('Switched DC motor/1','State/1');
sources={'State','cmdData','gains','adaptive','plantData','before','after'};
for k=1:4
    wire([sources{k} '/1'],sprintf('Online RLS and cascade/%d',k));
end
wire('State/1','Switched DC motor/1'); wire('Online RLS and cascade/1','Switched DC motor/2');
for k=5:7
    wire([sources{k} '/1'],sprintf('Switched DC motor/%d',k-2));
end
wire('Online RLS and cascade/1','Results/1');
save_system(m,fullfile(out,[m '.slx']));
end
