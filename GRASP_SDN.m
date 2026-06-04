function [sNodes, objVal, bestTime] = GRASP_SDN(G, n, candidates, Wmax, Cmax, timeLimit, r)
% GRASP_SDN - Greedy Randomized Adaptive Search Procedure for SDN Controller Placement
%
% Solves the Server Node Selection problem:
%   - Select n nodes from 'candidates' to place SDN controllers
%   - Minimize avgNS (average shortest path delay to closest controller)
%   - Subject to: maxNS <= Wmax  (worst client-to-controller delay)
%                 maxSS <= Cmax  (worst controller-to-controller delay)
%
% INPUTS:
%   G          - MATLAB graph object of the network
%   n          - number of server nodes (SDN controllers) to select
%   candidates - row vector of candidate node IDs
%   Wmax       - max allowed delay from any node to its closest server (constraint)
%   Cmax       - max allowed delay between any pair of servers (constraint)
%   timeLimit  - runtime limit in seconds
%   r          - Greedy Randomized parameter (RCL size); default=3
%
% OUTPUTS:
%   sNodes   - best feasible solution found (row vector of server node IDs)
%   objVal   - avgNS value of the best solution
%   bestTime - time (seconds) when the best solution was found

    if nargin < 7, r = 3; end

    nNodes = numnodes(G);
    sNodes = [];
    objVal = inf;
    bestTime = 0;

    tStart = tic;

    while toc(tStart) < timeLimit
        % --- GREEDY RANDOMIZED CONSTRUCTION ---
        candidate_pool = candidates;  % only select from candidates
        s = [];

        feasible_construction = true;
        for i = 1:n
            % Evaluate adding each candidate to current partial solution
            R = [];
            for j = candidate_pool
                trial = [s, j];
                [avgNS_t, ~, ~] = ObjectiveSNSP(G, trial, true, false, false);
                R = [R; j, avgNS_t]; 
            end

            if isempty(R)
                feasible_construction = false;
                break;
            end

            % Sort by avgNS (ascending = better for minimization)
            R = sortrows(R, 2);
            % Select randomly from top-r candidates (RCL)
            rActual = min(r, size(R, 1));
            chosen_idx = randi(rActual);
            e = R(chosen_idx, 1);
            s = [s, e]; %#ok<AGROW>
            candidate_pool = setdiff(candidate_pool, e);
        end

        if ~feasible_construction
            continue;
        end

        % --- LOCAL SEARCH (SA-HC: Steepest Ascent Hill Climbing) ---
        s = localSearch(G, s, candidates, Wmax, Cmax);

        % --- EVALUATE FEASIBILITY AND OBJECTIVE ---
        [avgNS_s, maxNS_s, maxSS_s] = ObjectiveSNSP(G, s, true, true, true);

        if maxNS_s <= Wmax && maxSS_s <= Cmax
            if avgNS_s < objVal
                objVal = avgNS_s;
                sNodes = s;
                bestTime = toc(tStart);
            end
        end
    end
end

% =========================================================================
function sBest = localSearch(G, s, candidates, Wmax, Cmax)
% SA-HC Local Search: swap one server node at a time with non-server candidates
% Keeps swapping as long as there is improvement (steepest ascent)

    nNodes = numnodes(G);
    improved = true;

    % Compute initial penalized objective
    objCurrent = penalizedObj(G, s, Wmax, Cmax);

    while improved
        improved = false;
        bestSwapObj = objCurrent;
        bestS = s;

        % Consider all possible 1-node swaps: remove one server, add one candidate
        nonServers = setdiff(candidates, s);
        for i = 1:length(s)
            for j = nonServers
                sNeigh = s;
                sNeigh(i) = j;
                objNeigh = penalizedObj(G, sNeigh, Wmax, Cmax);
                if objNeigh < bestSwapObj
                    bestSwapObj = objNeigh;
                    bestS = sNeigh;
                end
            end
        end

        if bestSwapObj < objCurrent
            s = bestS;
            objCurrent = bestSwapObj;
            improved = true;
        end
    end

    sBest = s;
end

% =========================================================================
function obj = penalizedObj(G, s, Wmax, Cmax)
% Penalized objective function to handle infeasible solutions during search
    [avgNS, maxNS, maxSS] = ObjectiveSNSP(G, s, true, true, true);
    obj = avgNS;
    if maxNS > Wmax
        obj = obj + 100 * (maxNS - Wmax);
    end
    if maxSS > Cmax
        obj = obj + 100 * (maxSS - Cmax);
    end
end
