%% ParseLPSolveResult.m
clear; clc;

L      = load('L200.txt');
G      = graph(L);
nNodes = numnodes(G);
n      = 8;
Wmax   = 700;
Cmax   = 500;

% =========================================================
% OPTION A: parse from CSV (reads ONLY the last column = final result)
% =========================================================
csvFile = 'SDN_problem_improved_lp.csv';  % change filename as needed
ilp_solution = [];

if ~isempty(csvFile) && exist(csvFile, 'file')
    fprintf('Parsing final solution from: %s\n', csvFile);
    fid2 = fopen(csvFile, 'rt');

    % Read header to find how many columns there are
    headerLine = fgetl(fid2);
    nCols = length(strsplit(headerLine, ';'));
    fprintf('Detected %d columns (last = final result).\n', nCols);

    while ~feof(fid2)
        line = fgetl(fid2);
        if ~ischar(line), break; end
        parts = strsplit(line, ';');
        if length(parts) < nCols, continue; end

        varName = strtrim(parts{1});
        lastVal = strtrim(parts{nCols});  % ONLY the last column

        % Match z_XX or zXX variable names
        tok = regexp(varName, '^z_?(\d+)$', 'tokens');
        if ~isempty(tok) && strcmp(lastVal, '1')
            ilp_solution(end+1) = str2double(tok{1}{1}); %#ok<AGROW>
        end
    end
    fclose(fid2);
    ilp_solution = sort(ilp_solution);
    fprintf('Solution (%d nodes): [%s]\n', length(ilp_solution), num2str(ilp_solution));
end

% =========================================================
% OPTION B: fill in manually
% =========================================================
if isempty(ilp_solution)
    ilp_solution = [53,59,63,91,107,113,118,120];
    fprintf('Using manually entered solution.\n');
end

% =========================================================
ilp_objective_raw = 38599;
ilp_runtime       = 3.896;
ilp_status        = 'OPTIMAL (proven, gap < 0.1%)';
% =========================================================

fprintf('\n=== ILP Solution Verification ===\n');
fprintf('Solution (%d nodes): [%s]\n', length(ilp_solution), num2str(ilp_solution));

if length(ilp_solution) ~= n
    fprintf('WARNING: expected %d nodes, got %d!\n', n, length(ilp_solution));
end

[avgNS, maxNS, maxSS] = ObjectiveSNSP(G, ilp_solution, true, true, true);

fprintf('\nObjective values:\n');
fprintf('  avgNS = %.4f\n', avgNS);
fprintf('  maxNS = %.1f  (<= %d: %s)\n', maxNS, Wmax, tf(maxNS <= Wmax));
fprintf('  maxSS = %.1f  (<= %d: %s)\n', maxSS, Cmax, tf(maxSS <= Cmax));
fprintf('\nlpsolve raw objective  = %.4f\n', ilp_objective_raw);
fprintf('Computed avgNS (obj/%d) = %.4f\n', nNodes, ilp_objective_raw / nNodes);
fprintf('\nRuntime : %.3f seconds\n', ilp_runtime);
fprintf('Status  : %s\n', ilp_status);

function s = tf(b)
    if b, s = 'OK'; else, s = 'VIOLATED'; end
end