function [sNodes, objVal, bestTime, numGenerations] = GA_SDN(G, n, candidates, Wmax, Cmax, timeLimit, popSize, mutProb, elitism, tournK)
% GA_SDN - Genetic Algorithm for SDN Controller Placement
%
% Solves the Server Node Selection problem:
%   - Select n nodes from 'candidates' to place SDN controllers
%   - Minimize avgNS (average shortest path delay to closest controller)
%   - Subject to: maxNS <= Wmax  (worst client-to-controller delay)
%                 maxSS <= Cmax  (worst controller-to-controller delay)
%
% INPUTS:
%   G             - MATLAB graph object of the network
%   n             - number of server nodes (SDN controllers) to select
%   candidates    - row vector of candidate node IDs
%   Wmax          - max allowed delay from any node to its closest server
%   Cmax          - max allowed delay between any pair of servers
%   timeLimit     - runtime limit in seconds
%   popSize       - population size |P|; default=100
%   mutProb       - mutation probability q; default=0.1
%   elitism       - number of elite individuals m to carry over; default=5
%   tournK        - tournament size k for parent selection; default=2
%
% OUTPUTS:
%   sNodes        - best feasible solution found
%   objVal        - avgNS value of the best solution
%   bestTime      - time when the best solution was found
%   numGenerations- number of generations completed

    if nargin < 7,  popSize   = 100; end
    if nargin < 8,  mutProb   = 0.1; end
    if nargin < 9,  elitism   = 5;   end
    if nargin < 10, tournK    = 2;   end

    nc = length(candidates);
    candidates = candidates(:)';  % force row vector
    sNodes = [];
    objVal = inf;
    bestTime = 0;
    numGenerations = 0;

    tStart = tic;

    % --- INITIALIZE POPULATION ---
    % Each individual = row of n candidate indices (positions in candidates array)
    P = zeros(popSize, n);
    fitness = zeros(popSize, 1);

    for i = 1:popSize
        perm = randperm(nc, n);
        P(i, :) = sort(candidates(perm));
        fitness(i) = penalizedObj(G, P(i,:), Wmax, Cmax);
    end

    % Track best overall
    [minFit, minIdx] = min(fitness);
    sBest = P(minIdx, :);
    fBest = minFit;
    [avgNS_b, maxNS_b, maxSS_b] = ObjectiveSNSP(G, sBest, true, true, true);
    if maxNS_b <= Wmax && maxSS_b <= Cmax
        sNodes = sBest;
        objVal = avgNS_b;
        bestTime = toc(tStart);
    end

    % --- MAIN GA LOOP ---
    while toc(tStart) < timeLimit

        % Sort population by fitness (ascending = better)
        [fitness, sortIdx] = sort(fitness);
        P = P(sortIdx, :);

        % Elite individuals carry over
        numElite = min(elitism, popSize);
        Pnew = P(1:numElite, :);
        fitnessNew = fitness(1:numElite);

        % Generate offspring to fill rest of population
        for i = (numElite+1):popSize
            % --- PARENT SELECTION: Tournament ---
            p1 = tournamentSelect(P, fitness, tournK);
            p2 = tournamentSelect(P, fitness, tournK);

            % --- CROSSOVER: Random gene selection from parents ---
            offspring = crossover(p1, p2, candidates, n);

            % --- MUTATION ---
            if rand() < mutProb
                offspring = mutate(offspring, candidates);
            end

            Pnew(i, :) = offspring;
            fitnessNew(i) = penalizedObj(G, offspring, Wmax, Cmax);
        end

        P = Pnew;
        fitness = fitnessNew;

        % Update best solution
        [minFitNew, minIdxNew] = min(fitness);
        if minFitNew < fBest
            fBest = minFitNew;
            sBest = P(minIdxNew, :);
            [avgNS_c, maxNS_c, maxSS_c] = ObjectiveSNSP(G, sBest, true, true, true);
            if maxNS_c <= Wmax && maxSS_c <= Cmax
                if avgNS_c < objVal
                    sNodes = sBest;
                    objVal = avgNS_c;
                    bestTime = toc(tStart);
                end
            end
        end

        numGenerations = numGenerations + 1;
    end
end

% =========================================================================
function parent = tournamentSelect(P, fitness, k)
% Select k random individuals and return the fittest one
    popSize = size(P, 1);
    idx = randperm(popSize, min(k, popSize));
    [~, best] = min(fitness(idx));
    parent = P(idx(best), :);
end

% =========================================================================
function offspring = crossover(p1, p2, candidates, n)
% Random gene combination: for each gene, pick from p1 or p2 (uniform crossover)
% Ensures offspring has exactly n unique candidates

    pool = union(p1, p2);  % union of both parents' genes
    % Random shuffle pool and pick n
    perm = randperm(length(pool));
    if length(pool) >= n
        offspring = sort(pool(perm(1:n)));
    else
        % If union < n, fill with random candidates not yet selected
        extra = setdiff(candidates, pool);
        needed = n - length(pool);
        extra = extra(randperm(length(extra), min(needed, length(extra))));
        offspring = sort([pool, extra]);
        if length(offspring) > n
            offspring = offspring(1:n);
        end
    end
end

% =========================================================================
function s = mutate(s, candidates)
% Replace one random gene with a random candidate not already in the individual
    notInS = setdiff(candidates, s);
    if isempty(notInS)
        return;
    end
    replaceIdx = randi(length(s));
    newNode = notInS(randi(length(notInS)));
    s(replaceIdx) = newNode;
    s = sort(s);
end

% =========================================================================
function obj = penalizedObj(G, s, Wmax, Cmax)
% Penalized objective to handle infeasible solutions during evolution
    [avgNS, maxNS, maxSS] = ObjectiveSNSP(G, s, true, true, true);
    obj = avgNS;
    if maxNS > Wmax
        obj = obj + 100 * (maxNS - Wmax);
    end
    if maxSS > Cmax
        obj = obj + 100 * (maxSS - Cmax);
    end
end