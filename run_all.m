function run_all()
% Run the five suites from this checkout without adding overlapping folders.
root=fileparts(mfilename('fullpath'));
restore=onCleanup(@()cd(root));
ids={'V30','V11','V12','V13','V14'};
suites={'run_v30','run_servo','run_v12','run_v13','run_v14'};
for i=1:numel(ids)
    cd(fullfile(root,'stages',ids{i}));
    clear functions
    out=feval(suites{i});
    logtext=fileread(fullfile(out,'run.log'));
    assert(contains(logtext,'PASS') || contains(logtext,'Simulink suite passed'),'Stage incomplete');
    fprintf('REPRO_OK %s %s\n',ids{i},out);
end
end
