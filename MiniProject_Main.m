%% MiniProject_Main.m
% Optimization Mini-Project - Simulação e Otimização 2025/2026
%
% Problem: SDN Controller Placement on Net200
%   - Select n=8 switches as SDN controller locations from candidates
%   - Minimize avgNS (average shortest path delay to closest controller)
%   - Constraints: maxNS <= Wmax=700, maxSS <= Cmax=500
%
% This script runs:
%   1. GRASP (10 runs, 60s each)
%   2. GA    (10 runs, 60s each)
%   3. ILP   (generates LP file for lpsolve, timeout=600s)
%   4. Comparison of all results
%   5. Multiple visualization plots

clear; clc; close all;

%% ========== LOAD NETWORK DATA ==========
fprintf('=== Loading Network Data ===\n');
Nodes    = load('Nodes200.txt');
Links    = load('Links200.txt');
L        = load('L200.txt');
G        = graph(L);
candidates = load('Candidates.txt');
candidates = candidates(:)';  % ensure row vector

nNodes = numnodes(G);
fprintf('Network: %d nodes, %d links\n', nNodes, size(Links,1));
fprintf('Candidates: %d nodes\n', length(candidates));

%% ========== PROBLEM PARAMETERS ==========
n    = 8;      % number of SDN controllers
Wmax = 700;    % max switch-to-controller delay
Cmax = 500;    % max controller-to-controller delay
nRuns = 10;     % runs per algorithm (set to 10 for final runs)
timeLimit = 60; % seconds per run

fprintf('\nProblem: n=%d, Wmax=%d, Cmax=%d\n', n, Wmax, Cmax);

%% ========== GRASP ==========
fprintf('\n=== GRASP (Greedy Randomized Adaptive Search Procedure) ===\n');
fprintf('Settings: r=3 (RCL size), SA-HC local search, time=%ds\n', timeLimit);
fprintf('Running %d times...\n', nRuns);

r_grasp = 3;

grasp_results = zeros(nRuns, 1);
grasp_solutions = cell(nRuns, 1);
grasp_times = zeros(nRuns, 1);

for run = 1:nRuns
    fprintf('  GRASP run %d/%d... ', run, nRuns);
    tRun = tic;
    [sol, obj, bTime] = GRASP_SDN(G, n, candidates, Wmax, Cmax, timeLimit, r_grasp);
    elapsed = toc(tRun);

    if isempty(sol)
        fprintf('No feasible solution found!\n');
        grasp_results(run) = inf;
    else
        grasp_results(run) = obj;
        grasp_solutions{run} = sol;
        grasp_times(run) = bTime;
        fprintf('avgNS = %.4f (best found at %.1fs)\n', obj, bTime);
    end
end

grasp_min = min(grasp_results(grasp_results < inf));
grasp_avg = mean(grasp_results(grasp_results < inf));
grasp_max = max(grasp_results(grasp_results < inf));
[~, grasp_best_run] = min(grasp_results);
grasp_best_sol = grasp_solutions{grasp_best_run};

fprintf('\n--- GRASP Summary ---\n');
fprintf('  Min avgNS: %.4f\n', grasp_min);
fprintf('  Avg avgNS: %.4f\n', grasp_avg);
fprintf('  Max avgNS: %.4f\n', grasp_max);
fprintf('  Best solution: [%s]\n', num2str(grasp_best_sol));

%% ========== GENETIC ALGORITHM ==========
fprintf('\n=== Genetic Algorithm (GA) ===\n');
fprintf('Settings: |P|=100, q=0.1, m=5 (elitism), k=2 (tournament), time=%ds\n', timeLimit);
fprintf('Running %d times...\n', nRuns);

popSize  = 100;
mutProb  = 0.1;
elitism  = 5;
tournK   = 2;

ga_results = zeros(nRuns, 1);
ga_solutions = cell(nRuns, 1);
ga_times = zeros(nRuns, 1);
ga_generations = zeros(nRuns, 1);

for run = 1:nRuns
    fprintf('  GA run %d/%d... ', run, nRuns);
    [sol, obj, bTime, nGen] = GA_SDN(G, n, candidates, Wmax, Cmax, timeLimit, ...
                                      popSize, mutProb, elitism, tournK);

    if isempty(sol)
        fprintf('No feasible solution found!\n');
        ga_results(run) = inf;
    else
        ga_results(run) = obj;
        ga_solutions{run} = sol;
        ga_times(run) = bTime;
        ga_generations(run) = nGen;
        fprintf('avgNS = %.4f (best at %.1fs, %d generations)\n', obj, bTime, nGen);
    end
end

ga_min = min(ga_results(ga_results < inf));
ga_avg = mean(ga_results(ga_results < inf));
ga_max = max(ga_results(ga_results < inf));
[~, ga_best_run] = min(ga_results);
ga_best_sol = ga_solutions{ga_best_run};

fprintf('\n--- GA Summary ---\n');
fprintf('  Min avgNS: %.4f\n', ga_min);
fprintf('  Avg avgNS: %.4f\n', ga_avg);
fprintf('  Max avgNS: %.4f\n', ga_max);
fprintf('  Avg generations: %.1f\n', mean(ga_generations(ga_generations > 0)));
fprintf('  Best solution: [%s]\n', num2str(ga_best_sol));

%% ========== ILP (EXACT METHOD) ==========
fprintf('\n=== ILP - Integer Linear Programming ===\n');
fprintf('Generating LP file for lpsolve...\n');

lpFilename = 'SDN_problem.lp';
% Uncomment to generate LP file:
 generateLP_SDN(G, n, candidates, Wmax, Cmax, lpFilename);

fprintf('\nLP file generated: %s\n', lpFilename);
fprintf('\nINSTRUCTIONS TO RUN lpsolve:\n');
fprintf('  1. Open lpsolve IDE\n');
fprintf('  2. Load file: %s\n', lpFilename);
fprintf('  3. Set Timeout = 600 seconds (Options tab)\n');
fprintf('  4. Run the solver\n');
fprintf('  5. Record: objective value, solution (which z_i = 1), runtime\n');
fprintf('\nExpected result format from lpsolve:\n');
fprintf('  z_XX = 1 means node XX is selected as a controller\n');
fprintf('  Objective value = sum of (delay * assignment) = total delay\n');
fprintf('  avgNS = Objective / %d (total number of nodes)\n', nNodes);

%% ========== PLOT ALL VISUALIZATIONS FOR BEST SOLUTIONS ==========
fprintf('\n=== Generating Visualization Plots ===\n');

%% ========== PLOT 1: Basic Topology (GRASP) ==========
if ~isempty(grasp_best_sol)
    figure('Name', 'GRASP - Basic Topology', 'Position', [100, 100, 800, 600]);
    plotTopology(Nodes, Links, grasp_best_sol);
    title(sprintf('GRASP Best Solution - Basic Topology (avgNS=%.4f)', grasp_min), 'FontSize', 12);
    fprintf('  Created: Figure 1 - GRASP Basic Topology\n');
end

%% ========== PLOT 2: Client Paths (all shortest paths in blue) ==========
if ~isempty(grasp_best_sol)
    figure('Name', 'GRASP - All Client Paths', 'Position', [100, 100, 800, 600]);
    plotClientPaths(Nodes, Links, grasp_best_sol, G);
    title(sprintf('GRASP Best Solution - All Client Shortest Paths (avgNS=%.4f)', grasp_min), 'FontSize', 12);
    
    % Add annotation with metrics
    [~, maxNS_g, maxSS_g] = ObjectiveSNSP(G, grasp_best_sol, false, true, true);
    annotation('textbox', [0.15, 0.02, 0.7, 0.05], ...
        'String', sprintf('maxNS=%.1f (<=%.0f: %s) | maxSS=%.1f (<=%.0f: %s)', ...
        maxNS_g, Wmax, feasStr(maxNS_g<=Wmax), maxSS_g, Cmax, feasStr(maxSS_g<=Cmax)), ...
        'HorizontalAlignment', 'center', 'FontSize', 10, 'EdgeColor', 'none');
    fprintf('  Created: Figure 2 - GRASP All Client Paths\n');
end

%% ========== PLOT 3: Worst Client Path (highlight longest path) ==========
if ~isempty(grasp_best_sol)
    figure('Name', 'GRASP - Worst Client Path', 'Position', [100, 100, 800, 600]);
    plotWorstClientPath(Nodes, Links, grasp_best_sol, G);
    title(sprintf('GRASP Best Solution - Worst Client Path (maxNS=%.1f)', maxNS_g), 'FontSize', 12);
    fprintf('  Created: Figure 3 - GRASP Worst Client Path\n');
end

%% ========== PLOT 4: Worst Server Path (between controllers) ==========
if ~isempty(grasp_best_sol)
    figure('Name', 'GRASP - Worst Server Path', 'Position', [100, 100, 800, 600]);
    plotWorstServerPath(Nodes, Links, grasp_best_sol, G);
    title(sprintf('GRASP Best Solution - Worst Controller Path (maxSS=%.1f)', maxSS_g), 'FontSize', 12);
    fprintf('  Created: Figure 4 - GRASP Worst Server Path\n');
end

%% ========== PLOT 5-8: Same four plots for GA best solution ==========
if ~isempty(ga_best_sol)
    [~, maxNS_ga, maxSS_ga] = ObjectiveSNSP(G, ga_best_sol, false, true, true);
    
    % Basic Topology
    figure('Name', 'GA - Basic Topology', 'Position', [100, 100, 800, 600]);
    plotTopology(Nodes, Links, ga_best_sol);
    title(sprintf('GA Best Solution - Basic Topology (avgNS=%.4f)', ga_min), 'FontSize', 12);
    fprintf('  Created: Figure 5 - GA Basic Topology\n');
    
    % Client Paths
    figure('Name', 'GA - All Client Paths', 'Position', [100, 100, 800, 600]);
    plotClientPaths(Nodes, Links, ga_best_sol, G);
    title(sprintf('GA Best Solution - All Client Shortest Paths (avgNS=%.4f)', ga_min), 'FontSize', 12);
    annotation('textbox', [0.15, 0.02, 0.7, 0.05], ...
        'String', sprintf('maxNS=%.1f (<=%.0f: %s) | maxSS=%.1f (<=%.0f: %s)', ...
        maxNS_ga, Wmax, feasStr(maxNS_ga<=Wmax), maxSS_ga, Cmax, feasStr(maxSS_ga<=Cmax)), ...
        'HorizontalAlignment', 'center', 'FontSize', 10, 'EdgeColor', 'none');
    fprintf('  Created: Figure 6 - GA All Client Paths\n');
    
    % Worst Client Path
    figure('Name', 'GA - Worst Client Path', 'Position', [100, 100, 800, 600]);
    plotWorstClientPath(Nodes, Links, ga_best_sol, G);
    title(sprintf('GA Best Solution - Worst Client Path (maxNS=%.1f)', maxNS_ga), 'FontSize', 12);
    fprintf('  Created: Figure 7 - GA Worst Client Path\n');
    
    % Worst Server Path
    figure('Name', 'GA - Worst Server Path', 'Position', [100, 100, 800, 600]);
    plotWorstServerPath(Nodes, Links, ga_best_sol, G);
    title(sprintf('GA Best Solution - Worst Controller Path (maxSS=%.1f)', maxSS_ga), 'FontSize', 12);
    fprintf('  Created: Figure 8 - GA Worst Server Path\n');
end

%% ========== PLOT 9: Side-by-side comparison figure ==========
if ~isempty(grasp_best_sol) && ~isempty(ga_best_sol)
    figure('Name', 'Solution Comparison', 'Position', [50, 50, 1200, 500]);
    
    % Left: GRASP solution
    subplot(1,2,1);
    plotClientPaths(Nodes, Links, grasp_best_sol, G);
    title(sprintf('GRASP: avgNS = %.4f', grasp_min), 'FontSize', 11);
    [~, maxNS_g, maxSS_g] = ObjectiveSNSP(G, grasp_best_sol, false, true, true);
    xlabel(sprintf('maxNS=%.1f, maxSS=%.1f', maxNS_g, maxSS_g));
    
    % Right: GA solution
    subplot(1,2,2);
    plotClientPaths(Nodes, Links, ga_best_sol, G);
    title(sprintf('GA: avgNS = %.4f', ga_min), 'FontSize', 11);
    [~, maxNS_ga, maxSS_ga] = ObjectiveSNSP(G, ga_best_sol, false, true, true);
    xlabel(sprintf('maxNS=%.1f, maxSS=%.1f', maxNS_ga, maxSS_ga));
    
    sgtitle('GRASP vs GA - Best Solutions Comparison', 'FontSize', 14);
    fprintf('  Created: Figure 9 - GRASP vs GA Comparison\n');
end

%% ========== PLOT 10: Individual solution details (if both exist) ==========
if ~isempty(grasp_best_sol)
    figure('Name', 'GRASP Solution Details', 'Position', [100, 100, 900, 700]);
    
    % Subplot 1: Client Paths
    subplot(2,2,1);
    plotClientPaths(Nodes, Links, grasp_best_sol, G);
    title('All Client Paths', 'FontSize', 10);
    
    % Subplot 2: Worst Client Path
    subplot(2,2,2);
    plotWorstClientPath(Nodes, Links, grasp_best_sol, G);
    title(sprintf('Worst Client Path (maxNS=%.1f)', maxNS_g), 'FontSize', 10);
    
    % Subplot 3: Worst Server Path
    subplot(2,2,3);
    plotWorstServerPath(Nodes, Links, grasp_best_sol, G);
    title(sprintf('Worst Controller Path (maxSS=%.1f)', maxSS_g), 'FontSize', 10);
    
    % Subplot 4: Basic Topology
    subplot(2,2,4);
    plotTopology(Nodes, Links, grasp_best_sol);
    title('Basic Topology', 'FontSize', 10);
    
    sgtitle(sprintf('GRASP Best Solution - avgNS=%.4f', grasp_min), 'FontSize', 12);
    fprintf('  Created: Figure 10 - GRASP Solution Details (4-in-1)\n');
end

if ~isempty(ga_best_sol)
    figure('Name', 'GA Solution Details', 'Position', [100, 100, 900, 700]);
    
    % Subplot 1: Client Paths
    subplot(2,2,1);
    plotClientPaths(Nodes, Links, ga_best_sol, G);
    title('All Client Paths', 'FontSize', 10);
    
    % Subplot 2: Worst Client Path
    subplot(2,2,2);
    plotWorstClientPath(Nodes, Links, ga_best_sol, G);
    title(sprintf('Worst Client Path (maxNS=%.1f)', maxNS_ga), 'FontSize', 10);
    
    % Subplot 3: Worst Server Path
    subplot(2,2,3);
    plotWorstServerPath(Nodes, Links, ga_best_sol, G);
    title(sprintf('Worst Controller Path (maxSS=%.1f)', maxSS_ga), 'FontSize', 10);
    
    % Subplot 4: Basic Topology
    subplot(2,2,4);
    plotTopology(Nodes, Links, ga_best_sol);
    title('Basic Topology', 'FontSize', 10);
    
    sgtitle(sprintf('GA Best Solution - avgNS=%.4f', ga_min), 'FontSize', 12);
    fprintf('  Created: Figure 11 - GA Solution Details (4-in-1)\n');
end

%% ========== PRINT DETAILED METRICS ==========
fprintf('\n=== DETAILED METRICS ===\n');
fprintf('\n%-15s %-12s %-12s %-12s %-12s %-12s\n', 'Method', 'avgNS', 'maxNS', 'maxSS', 'Feasible', 'Time(s)');
fprintf('%s\n', repmat('-',1,80));

if ~isempty(grasp_best_sol)
    [~, maxNS_g, maxSS_g] = ObjectiveSNSP(G, grasp_best_sol, false, true, true);
    feasible_g = (maxNS_g <= Wmax && maxSS_g <= Cmax);
    fprintf('%-15s %-12.4f %-12.1f %-12.1f %-12s %-12.2f\n', ...
        'GRASP Best', grasp_min, maxNS_g, maxSS_g, feasStr(feasible_g), grasp_times(grasp_best_run));
    fprintf('%-15s %-12.4f %-12s %-12s %-12s %-12s\n', ...
        'GRASP Avg', grasp_avg, '-', '-', '-', '-');
end

if ~isempty(ga_best_sol)
    [~, maxNS_ga, maxSS_ga] = ObjectiveSNSP(G, ga_best_sol, false, true, true);
    feasible_ga = (maxNS_ga <= Wmax && maxSS_ga <= Cmax);
    fprintf('%-15s %-12.4f %-12.1f %-12.1f %-12s %-12.2f\n', ...
        'GA Best', ga_min, maxNS_ga, maxSS_ga, feasStr(feasible_ga), ga_times(ga_best_run));
    fprintf('%-15s %-12.4f %-12s %-12s %-12s %-12s\n', ...
        'GA Avg', ga_avg, '-', '-', '-', '-');
end

fprintf('\nNote: ILP results to be added after running lpsolve\n');
fprintf('\n=== All figures displayed on screen ===\n');
fprintf('Total figures created: ');
count = 0;
if ~isempty(grasp_best_sol), count = count + 4; end
if ~isempty(ga_best_sol), count = count + 4; end
if ~isempty(grasp_best_sol) && ~isempty(ga_best_sol), count = count + 1; end
if ~isempty(grasp_best_sol), count = count + 1; end
if ~isempty(ga_best_sol), count = count + 1; end
fprintf('%d\n', count);
fprintf('\nYou can manually save any figure using File > Save As in the figure window\n');

%% ========== HELPER FUNCTIONS ==========
function s = feasStr(b)
    if b
        s = 'OK';
    else
        s = 'VIOLATED';
    end
end