%% TestGA_Settings.m
% Script to test different GA settings and select the best ones
% Tests popSize, mutProb, elitism, tournK combinations
%
% Run this BEFORE MiniProject_Main.m to justify your GA settings

clear; clc;

L        = load('L200.txt');
G        = graph(L);
candidates = load('Candidates.txt');
candidates = candidates(:)';  % ensure row vector

n    = 8;
Wmax = 700;
Cmax = 500;
testTime = 20;   % shorter test runs
nTestRuns = 5;

fprintf('=== Testing GA Settings ===\n\n');

%% Test 1: Population size
fprintf('--- Test 1: Population Size (q=0.1, m=5, k=2) ---\n');
fprintf('%-12s %-12s %-12s %-12s\n', 'popSize', 'Min avgNS', 'Avg avgNS', 'Avg Gen');
fprintf('%s\n', repmat('-',1,52));
for popSize = [50, 100, 200]
    results = zeros(nTestRuns,1);
    gens = zeros(nTestRuns,1);
    for run = 1:nTestRuns
        [~, obj, ~, ng] = GA_SDN(G, n, candidates, Wmax, Cmax, testTime, popSize, 0.1, 5, 2);
        results(run) = obj; gens(run) = ng;
    end
    valid = results(results < inf);
    fprintf('%-12d %-12.4f %-12.4f %-12.1f\n', popSize, min(valid), mean(valid), mean(gens));
end

%% Test 2: Mutation probability
fprintf('\n--- Test 2: Mutation Probability (|P|=100, m=5, k=2) ---\n');
fprintf('%-12s %-12s %-12s\n', 'mutProb', 'Min avgNS', 'Avg avgNS');
fprintf('%s\n', repmat('-',1,40));
for mutProb = [0.05, 0.1, 0.2]
    results = zeros(nTestRuns,1);
    for run = 1:nTestRuns
        [~, obj, ~, ~] = GA_SDN(G, n, candidates, Wmax, Cmax, testTime, 100, mutProb, 5, 2);
        results(run) = obj;
    end
    valid = results(results < inf);
    fprintf('%-12.2f %-12.4f %-12.4f\n', mutProb, min(valid), mean(valid));
end

%% Test 3: Tournament size
fprintf('\n--- Test 3: Tournament Size k (|P|=100, q=0.1, m=5) ---\n');
fprintf('%-12s %-12s %-12s\n', 'tournK', 'Min avgNS', 'Avg avgNS');
fprintf('%s\n', repmat('-',1,40));
for k = [2, 3, 5]
    results = zeros(nTestRuns,1);
    for run = 1:nTestRuns
        [~, obj, ~, ~] = GA_SDN(G, n, candidates, Wmax, Cmax, testTime, 100, 0.1, 5, k);
        results(run) = obj;
    end
    valid = results(results < inf);
    fprintf('%-12d %-12.4f %-12.4f\n', k, min(valid), mean(valid));
end

fprintf('\n=> Select the settings that consistently give the lowest Min avgNS.\n');
fprintf('   Recommended baseline: |P|=100, q=0.1, m=5, k=2 (from class slides).\n');