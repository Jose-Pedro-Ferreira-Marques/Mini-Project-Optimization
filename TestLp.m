function TestLp(G, n, candidates, Wmax, Cmax, targetAvgNS, filename)
% generateLP_SDN_Verification - LP to check if better solution exists
% This formulation is much smaller and lpsolve can solve it quickly

    if nargin < 7
        filename = 'SDN_verify.lp';
    end

    nNodes = numnodes(G);
    candidates = sort(candidates(:)');
    nc = length(candidates);
    D = distances(G);
    
    % Target total delay (avgNS * nNodes)
    targetTotal = targetAvgNS * nNodes;
    
    fprintf('\n========================================\n');
    fprintf('Generating VERIFICATION LP\n');
    fprintf('Question: Can we beat avgNS = %.4f?\n', targetAvgNS);
    fprintf('Target total delay < %.2f\n', targetTotal);
    fprintf('========================================\n');
    
    % Build feasibility sets (only include assignments within Wmax)
    fprintf('Building feasibility sets...\n');
    Ns = cell(nNodes, 1);
    nAssignments = 0;
    
    for v = 1:nNodes
        Ns{v} = candidates(D(v, candidates) <= Wmax);
        nAssignments = nAssignments + length(Ns{v});
        if isempty(Ns{v})
            error('Node %d has no candidate within Wmax', v);
        end
    end
    fprintf('  Assignment variables: %d\n', nAssignments);
    
    % Build Cmax constraints
    fprintf('Building Cmax constraints...\n');
    incPairs = [];
    for i = 1:nc-1
        for j = i+1:nc
            if D(candidates(i), candidates(j)) > Cmax
                incPairs = [incPairs; candidates(i), candidates(j)];
            end
        end
    end
    fprintf('  Incompatible pairs: %d\n', size(incPairs, 1));
    
    % Write LP file
    fid = fopen(filename, 'wt');
    
    fprintf(fid, '/* ================================================================= */\n');
    fprintf(fid, '/* SDN CONTROLLER PLACEMENT - OPTIMALITY VERIFICATION              */\n');
    fprintf(fid, '/* ================================================================= */\n');
    fprintf(fid, '/* Question: Can we achieve avgNS < %.4f?                          */\n', targetAvgNS);
    fprintf(fid, '/* i.e., total delay < %.2f                                        */\n', targetTotal);
    fprintf(fid, '/* ================================================================= */\n\n');
    
    % OBJECTIVE: Minimize total delay
    fprintf(fid, '/* OBJECTIVE: Minimize total delay */\n');
    fprintf(fid, 'min: ');
    first = true;
    for v = 1:nNodes
        for c = Ns{v}
            if first
                fprintf(fid, '%.4f g_%d_%d', D(v,c), v, c);
                first = false;
            else
                fprintf(fid, ' + %.4f g_%d_%d', D(v,c), v, c);
            end
        end
    end
    fprintf(fid, ';\n\n');
    
    % CONSTRAINT 1: Exactly n controllers
    fprintf(fid, '/* Constraint 1: Exactly %d controllers */\n', n);
    fprintf(fid, 'exactly_n: ');
    for i = 1:nc
        if i == 1
            fprintf(fid, 'z_%d', candidates(i));
        else
            fprintf(fid, ' + z_%d', candidates(i));
        end
    end
    fprintf(fid, ' = %d;\n\n', n);
    
    % CONSTRAINT 2: Each node assigned to exactly one controller
    fprintf(fid, '/* Constraint 2: Assignment constraints */\n');
    for v = 1:nNodes
        fprintf(fid, 'assign_%d: ', v);
        for i = 1:length(Ns{v})
            if i == 1
                fprintf(fid, 'g_%d_%d', v, Ns{v}(i));
            else
                fprintf(fid, ' + g_%d_%d', v, Ns{v}(i));
            end
        end
        fprintf(fid, ' = 1;\n');
    end
    fprintf(fid, '\n');
    
    % CONSTRAINT 3: Assignment only to selected controllers
    fprintf(fid, '/* Constraint 3: Link constraints */\n');
    for v = 1:nNodes
        for c = Ns{v}
            fprintf(fid, 'link_%d_%d: g_%d_%d - z_%d <= 0;\n', v, c, v, c, c);
        end
    end
    fprintf(fid, '\n');
    
    % CONSTRAINT 4: Cmax constraints
    fprintf(fid, '/* Constraint 4: Cmax constraints */\n');
    for idx = 1:size(incPairs, 1)
        fprintf(fid, 'cmax_%d: z_%d + z_%d <= 1;\n', idx, incPairs(idx,1), incPairs(idx,2));
    end
    fprintf(fid, '\n');
    
    % CONSTRAINT 5: Must beat current best (UPPER BOUND)
    fprintf(fid, '/* Constraint 5: Must be better than current best solution */\n');
    fprintf(fid, 'must_beat_best: ');
    first = true;
    for v = 1:nNodes
        for c = Ns{v}
            if first
                fprintf(fid, '%.4f g_%d_%d', D(v,c), v, c);
                first = false;
            else
                fprintf(fid, ' + %.4f g_%d_%d', D(v,c), v, c);
            end
        end
    end
    fprintf(fid, ' <= %.2f;\n\n', targetTotal - 0.01);
    
    % CONSTRAINT 6: Non-candidates fixed to 0
    fprintf(fid, '/* Constraint 6: Non-candidates */\n');
    nonCand = setdiff(1:nNodes, candidates);
    for v = nonCand
        fprintf(fid, 'fix_%d: z_%d = 0;\n', v, v);
    end
    fprintf(fid, '\n');
    
    % Binary declarations
    fprintf(fid, '/* Binary variables */\n');
    fprintf(fid, 'bin ');
    for i = 1:nc
        if i > 1
            fprintf(fid, ',');
        end
        fprintf(fid, 'z_%d', candidates(i));
    end
    fprintf(fid, ';\n');
    
    fprintf(fid, 'bin ');
    first_g = true;
    for v = 1:nNodes
        for c = Ns{v}
            if first_g
                fprintf(fid, 'g_%d_%d', v, c);
                first_g = false;
            else
                fprintf(fid, ', g_%d_%d', v, c);
            end
        end
    end
    fprintf(fid, ';\n');
    
    fclose(fid);
    
    fprintf('\n========================================\n');
    fprintf('LP file written: %s\n', filename);
    fprintf('Variables: %d (z:%d, g:%d)\n', nc + nAssignments, nc, nAssignments);
    fprintf('Constraints: %d\n', 1 + nNodes + nAssignments + size(incPairs,1) + 1 + length(nonCand));
    fprintf('========================================\n\n');
end