function show_servo()
% Open latest validated model and its tracking comparison.
base=fileparts(mfilename('fullpath'));
logs=dir(fullfile(base,'*','run.log'));
[~,idx]=sort([logs.datenum],'descend');
for j=idx(:)'
    folder=logs(j).folder;
    if contains(fileread(fullfile(folder,'run.log')),'Simulink suite passed')
        open_system(fullfile(folder,'ServoAxis_V11.slx'));
        figure('Name','Servo V1.1','NumberTitle','off');
        image(imread(fullfile(folder,'tracking.png'))); axis image off
        disp(readtable(fullfile(folder,'metrics.csv')));
        return
    end
end
error('No validated model. Run run_servo first.');
end
