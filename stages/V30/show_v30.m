function show_v30()
base=fileparts(mfilename('fullpath'));
logs=dir(fullfile(base,'*','run.log'));
[~,order]=sort([logs.datenum],'descend');
for k=order(:)'
    folder=logs(k).folder;
    if contains(fileread(fullfile(folder,'run.log')),'V3.0 PASS')
        open_system(fullfile(folder,'ServoAxis_V30.slx'));
        figure('Name','Servo V3.0','NumberTitle','off');
        image(imread(fullfile(folder,'comparison.png'))); axis image off
        disp(readtable(fullfile(folder,'metrics.csv')));
        return
    end
end
error('Run run_v30 first.');
end
