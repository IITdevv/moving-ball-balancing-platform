function results = run_all_tests()
%RUN_ALL_TESTS Run every MATLAB test in matlab/tests; errors if any test fails.
root = setup_paths();
results = runtests(fullfile(root, 'matlab', 'tests'));
disp(table(results));
assert(all([results.Passed]), 'Some MATLAB tests failed.');
fprintf('ALL %d MATLAB TESTS PASSED\n', numel(results));
end
