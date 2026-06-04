%% TestGRASP_Settings.m
% Script to test different GRASP settings and select the best ones
% Tests the r parameter (RCL size) with short runs
%
% Run this BEFORE MiniProject_Main.m to justify your choice of r

clear; clc;

Nodes    = load('Nodes200.txt');
Links    = load('Links200.txt');
L        = load('L200.txt');
G        = graph(L);
candidates = load('Candidates.txt');
candidates = candidates(:)';  % ensure row vector

n    = 8;
Wmax = 700;
Cmax = 500;
testTime = 20;   % shorter test runs to compare settings
nTestRuns = 5;

r_values = [2, 3, 5, 8];  % RCL sizes to test

fprintf('Testing GRASP with different r values (%d runs each, %ds each)\n', nTestRuns, testTime);
fprintf('%-8s %-12s %-12s %-12s\n', 'r', 'Min avgNS', 'Avg avgNS', 'Max avgNS');
fprintf('%s\n', repmat('-',1,50));

for r = r_values
    results = zeros(nTestRuns, 1);
    for run = 1:nTestRuns
        [~, obj, ~] = GRASP_SDN(G, n, candidates, Wmax, Cmax, testTime, r);
        if isempty(obj) || isinf(obj)
            results(run) = inf;
        else
            results(run) = obj;
        end
    end
    valid = results(results < inf);
    if isempty(valid)
        fprintf('%-8d %-12s %-12s %-12s\n', r, 'inf', 'inf', 'inf');
    else
        fprintf('%-8d %-12.4f %-12.4f %-12.4f\n', r, min(valid), mean(valid), max(valid));
    end
end
fprintf('\n=> Choose the r value that gives the lowest Min avgNS.\n');
fprintf('   Typically r=3 or r=5 balances randomness and greediness well.\n');