function generateLP_SDN(G, n, candidates, Wmax, Cmax, filename)
% generateLP_SDN - Generates an LP file for the SDN Controller Placement problem
%
% Variables:
%   x_j   = 1 if candidate j is selected as a controller  (BINARY)
%   y_i_j = 1 if node i is assigned to controller j       (CONTINUOUS)
%
% Key optimisation vs naive formulation:
%   Only x_j variables are declared binary. The y_i_j variables are left
%   continuous (bounded [0,1] implicitly by the assignment constraints).
%   Because the LP relaxation of y is already integral at any vertex of the
%   feasible polytope, lpsolve solves far fewer B&B nodes while still
%   finding the correct integer solution.
%
% INPUTS:
%   G          - MATLAB graph object of the network
%   n          - number of SDN controllers to place
%   candidates - row vector of candidate node IDs
%   Wmax       - max allowed delay from any node to its closest controller
%   Cmax       - max allowed delay between any pair of controllers
%   filename   - output LP file name (default: 'SDN_problem.lp')

    if nargin < 6
        filename = 'SDN_problem.lp';
    end

    candidates = round(candidates(:)');   % ensure sorted row vector
    nNodes     = numnodes(G);
    N          = size(distances(G), 1);   % = nNodes
    K          = length(candidates);

    fprintf('\n========================================\n');
    fprintf('Generating LP formulation\n');
    fprintf('  File     : %s\n', filename);
    fprintf('  n=%d   Wmax=%d   Cmax=%d\n', n, Wmax, Cmax);
    fprintf('  Nodes=%d   Candidates=%d\n', nNodes, K);
    fprintf('========================================\n');

    %% 1. All-pairs shortest-path distances
    fprintf('1. Computing all-pairs shortest-path distances...\n');
    D = distances(G);
    fprintf('   Done (%d x %d matrix).\n', nNodes, nNodes);

    %% 2. Build valid-assignment sets  valid_pairs{i}
    %     For each node i keep only candidates j with D(i,j) <= Wmax.
    %     If a node has no such candidate the problem is infeasible.
    fprintf('2. Building valid assignment sets (Wmax=%d)...\n', Wmax);
    valid_pairs    = cell(nNodes, 1);
    nAssignments   = 0;
    infeasible_nodes = [];

    for i = 1:nNodes
        vp = [];
        for k = 1:K
            j = candidates(k);
            if D(i, j) <= Wmax
                vp(end+1) = k; %#ok<AGROW>
            end
        end
        valid_pairs{i} = vp;
        nAssignments   = nAssignments + length(vp);
        if isempty(vp)
            infeasible_nodes(end+1) = i; %#ok<AGROW>
        end
    end

    if ~isempty(infeasible_nodes)
        error('Nodes %s have no candidate within Wmax=%d. Problem is infeasible.', ...
              num2str(infeasible_nodes), Wmax);
    end
    fprintf('   All %d nodes have at least one reachable candidate.\n', nNodes);
    fprintf('   Total y variables: %d\n', nAssignments);

    %% 3. Build Cmax incompatible pairs
    fprintf('3. Building Cmax incompatibility list (Cmax=%d)...\n', Cmax);
    incPairs = [];
    for k1 = 1:K
        j1 = candidates(k1);
        for k2 = k1+1:K
            j2 = candidates(k2);
            if D(j1, j2) > Cmax
                incPairs(end+1, :) = [j1, j2]; %#ok<AGROW>
            end
        end
    end
    fprintf('   Incompatible pairs: %d\n', size(incPairs, 1));

    %% 4. Write LP file
    fprintf('4. Writing LP file: %s\n', filename);
    fid = fopen(filename, 'wt');
    if fid == -1
        error('Cannot open file for writing: %s', filename);
    end

    % ---- Header ----
    fprintf(fid, '/* ================================================================ */\n');
    fprintf(fid, '/* SDN Controller Placement - ILP Model                             */\n');
    fprintf(fid, '/* n=%d   Wmax=%d   Cmax=%d   Nodes=%d   Candidates=%d             */\n', ...
            n, Wmax, Cmax, nNodes, K);
    fprintf(fid, '/*                                                                  */\n');
    fprintf(fid, '/* Variables:                                                       */\n');
    fprintf(fid, '/*   x_j   = 1 if candidate j is selected as controller (binary)   */\n');
    fprintf(fid, '/*   y_i_j = fraction of node i assigned to controller j (cont.)   */\n');
    fprintf(fid, '/*                                                                  */\n');
    fprintf(fid, '/* Only x_j are declared binary; y_i_j are continuous - this        */\n');
    fprintf(fid, '/* dramatically reduces B&B nodes while preserving integrality.    */\n');
    fprintf(fid, '/* ================================================================ */\n\n');

    % ---- Objective: minimise avgNS = (1/N) * sum_i sum_j D(i,j)*y_i_j ----
    fprintf(fid, '/* OBJECTIVE: Minimise average node-to-controller delay (avgNS) */\n');
    fprintf(fid, '/* Coefficients are D(i,j)/N so the objective value = avgNS directly */\n');
    fprintf(fid, 'min:');
    first_term = true;
    for i = 1:nNodes
        for idx = valid_pairs{i}
            j    = candidates(idx);
            coef = D(i, j) / nNodes;
            if coef == 0, continue; end
            if first_term
                fprintf(fid, ' %.6f y_%d_%d', coef, i, j);
                first_term = false;
            else
                fprintf(fid, ' + %.6f y_%d_%d', coef, i, j);
            end
        end
    end
    if first_term
        fprintf(fid, ' 0');   % edge case: all distances zero
    end
    fprintf(fid, ';\n\n');

    % ---- Constraint A: Exactly n controllers ----
    fprintf(fid, '/* (A) Exactly %d controllers must be selected */\n', n);
    fprintf(fid, 'n_controllers:');
    for k = 1:K
        if k == 1
            fprintf(fid, ' x_%d', candidates(k));
        else
            fprintf(fid, ' + x_%d', candidates(k));
        end
    end
    fprintf(fid, ' = %d;\n\n', n);

    % ---- Constraint B: Each node assigned to exactly one controller ----
    fprintf(fid, '/* (B) Each node assigned to exactly one valid controller */\n');
    for i = 1:nNodes
        fprintf(fid, 'assign_%d:', i);
        vp = valid_pairs{i};
        for k = 1:length(vp)
            j = candidates(vp(k));
            if k == 1
                fprintf(fid, ' y_%d_%d', i, j);
            else
                fprintf(fid, ' + y_%d_%d', i, j);
            end
        end
        fprintf(fid, ' = 1;\n');
    end
    fprintf(fid, '\n');

    % ---- Constraint C: Assignment only to selected controllers: y_i_j <= x_j ----
    fprintf(fid, '/* (C) Assignment only to selected controllers: y_i_j <= x_j */\n');
    for i = 1:nNodes
        for idx = valid_pairs{i}
            j = candidates(idx);
            fprintf(fid, 'link_%d_%d: y_%d_%d - x_%d <= 0;\n', i, j, i, j, j);
        end
    end
    fprintf(fid, '\n');

    % ---- Constraint D: Cmax — incompatible controller pairs cannot both be selected ----
    fprintf(fid, '/* (D) Cmax: any pair of controllers must be within Cmax=%d of each other */\n', Cmax);
    for idx = 1:size(incPairs, 1)
        fprintf(fid, 'cmax_%d_%d: x_%d + x_%d <= 1;\n', ...
                incPairs(idx,1), incPairs(idx,2), ...
                incPairs(idx,1), incPairs(idx,2));
    end
    fprintf(fid, '\n');

    % ---- Binary declarations: ONLY x_j ----
    fprintf(fid, '/* BINARY declarations: only controller-selection variables x_j */\n');
    fprintf(fid, '/* y_i_j are continuous — LP relaxation is integral at vertices  */\n');
    fprintf(fid, 'bin ');
    for k = 1:K
        if k == 1
            fprintf(fid, 'x_%d', candidates(k));
        else
            fprintf(fid, ', x_%d', candidates(k));
        end
    end
    fprintf(fid, ';\n');

    fclose(fid);

    %% 5. Summary
    nConstr = 1 + nNodes + nAssignments + size(incPairs, 1);
    fprintf('\n========================================\n');
    fprintf('LP file written successfully: %s\n', filename);
    fprintf('  Variables  : %d x  +  %d y  =  %d total\n', K, nAssignments, K + nAssignments);
    fprintf('  Binary vars: %d  (x only)\n', K);
    fprintf('  Constraints: %d\n', nConstr);
    fprintf('    (A) Controller count : 1\n');
    fprintf('    (B) Assignment       : %d\n', nNodes);
    fprintf('    (C) Link (y<=x)      : %d\n', nAssignments);
    fprintf('    (D) Cmax pairs       : %d\n', size(incPairs, 1));
    fprintf('\nTo solve with lpsolve:\n');
    fprintf('  1. Open lpsolve IDE\n');
    fprintf('  2. File > Open > "%s"\n', filename);
    fprintf('  3. Options: Timeout = 600 s\n');
    fprintf('  4. Run. The objective value IS avgNS (coefficients already divided by N).\n');
    fprintf('========================================\n\n');
end