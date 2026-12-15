function show_v14()
base=fileparts(mfilename('fullpath'));
logs=dir(fullfile(base,'*','run.log'));
[~,order]=sort([logs.datenum],'descend');
for k=order(:)'
    folder=logs(k).folder;
    if contains(fileread(fullfile(folder,'run.log')),'V1.4 PASS')
        open_system(fullfile(folder,'ServoAxis_V14.slx'));
        figure('Name','Servo V1.4','NumberTitle','off');
        image(imread(fullfile(folder,'comparison.png'))); axis image off
        disp(readtable(fullfile(folder,'metrics.csv')));
        return
    end
end
error('Run run_v14 first.');
end
