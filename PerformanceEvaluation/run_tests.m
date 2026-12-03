function results=run_tests()
root=fileparts(mfilename('fullpath')); addpath(root); results=runtests(fullfile(root,'tests')); disp(results); assert(all([results.Passed]),'Metric verification failed');
end
