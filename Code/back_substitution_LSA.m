function  pe_bs = back_substitution_LSA(a, b,A_matrix, sat,A,c_epoch)

    % Initialization
    P = cell(a,1);
    % Static parameters
    bs_lsa.static.A1 = cell(a,1);
    bs_lsa.static.A2 = cell(a,1); 
    bs_lsa.static.N11 = cell(a,1);
    bs_lsa.static.N12 = cell(a,1);
    bs_lsa.static.N21 = cell(a,1);
    bs_lsa.static.N22 = cell(a,1);
    bs_lsa.static.n1 = cell(a,1);
    bs_lsa.static.n2 = cell(a,1);
    % Kinematic parameters
    bs_lsa.kinematic.A1 = cell(a,1);
    bs_lsa.kinematic.A2 = cell(a,1);
    bs_lsa.kinematic.N11 = cell(a,1);
    bs_lsa.kinematic.N12 = cell(a,1);
    bs_lsa.kinematic.N21 = cell(a,1);
    bs_lsa.kinematic.N22 = cell(a,1);
    bs_lsa.kinematic.n1 = cell(a,1);
    bs_lsa.kinematic.n2 = cell(a,1);    
 
    for i=1:a
        P{i} = diag(A_matrix.P_elements{i}); 

        % Static variables 
        bs_lsa.static.A1{i} = A_matrix.static_c{i}(:,1:25);
        bs_lsa.static.A2{i} = A_matrix.static_c{i}(:,25+(i-1));    
        bs_lsa.static.N11{i} = bs_lsa.static.A1{i}'*P{i} *bs_lsa.static.A1{i} ;
        bs_lsa.static.N12{i} = bs_lsa.static.A1{i}'*P{i} *bs_lsa.static.A2{i} ;
        bs_lsa.static.N21{i} = bs_lsa.static.N12{i}';
        bs_lsa.static.N22{i} = bs_lsa.static.A2{i}'*P{i} *bs_lsa.static.A2{i} ;
        bs_lsa.static.n1{i} = bs_lsa.static.A1{i}'*P{i}*(A_matrix.l_c{i});
        bs_lsa.static.n2{i} = bs_lsa.static.A2{i}'*P{i}*(A_matrix.l_c{i});

        % Kinematic Variables
        bs_lsa.kinematic.A1{i} = A_matrix.kinematic_c{i}(:,1:22);
        bs_lsa.kinematic.A2{i} = A_matrix.kinematic_c{i}(:,22+(i-1)*4:22+(i-1)*4+3);  
        bs_lsa.kinematic.N11{i} = bs_lsa.kinematic.A1{i}'*P{i} *bs_lsa.kinematic.A1{i} ;
        bs_lsa.kinematic.N12{i} = bs_lsa.kinematic.A1{i}'*P{i} *bs_lsa.kinematic.A2{i} ;
        bs_lsa.kinematic.N21{i} = bs_lsa.kinematic.N12{i}';
        bs_lsa.kinematic.N22{i} = bs_lsa.kinematic.A2{i}'*P{i} *bs_lsa.kinematic.A2{i} ;
        bs_lsa.kinematic.n1{i} = bs_lsa.kinematic.A1{i}'*P{i}*(A_matrix.l_c{i});
        bs_lsa.kinematic.n2{i} = bs_lsa.kinematic.A2{i}'*P{i}*(A_matrix.l_c{i});  
    end

    % Static variables
    g.s.N11 = sum(cat(3,bs_lsa.static.N11{:}),3);
    g.s.N12 = sum(cat(3,bs_lsa.static.N12{:}),3);
    g.s.N21 = g.s.N12';
    g.s.N22 = sum(cat(3,bs_lsa.static.N22{:}),3);
    g.s.n1 = sum(cat(3,bs_lsa.static.n1{:}),3);
    g.s.n2 = sum(cat(3,bs_lsa.static.n2{:}),3);

    % Kinematic variables
    g.k.N11 = sum(cat(3,bs_lsa.kinematic.N11{:}),3);
    g.k.N12 = sum(cat(3,bs_lsa.kinematic.N12{:}),3);
    g.k.N21 = g.k.N12';
    g.k.N22 = sum(cat(3,bs_lsa.kinematic.N22{:}),3);
    g.k.n1 = sum(cat(3,bs_lsa.kinematic.n1{:}),3);
    g.k.n2 = sum(cat(3,bs_lsa.kinematic.n2{:}),3); 

    % Global parameters-static
    g.s.N11_bar = g.s.N11-g.s.N12*g.s.N22^-1*g.s.N21;
    g.s.n1_bar = g.s.n1 - g.s.N12*g.s.N22^-1*g.s.n2;
    pe_bs.static.Q11 = g.s.N11_bar^-1;
    pe_bs.static.x1_hat = pe_bs.static.Q11*g.s.n1_bar;

    %global parameters-kinematic
    g.k.N11_bar = g.k.N11-g.k.N12*g.k.N22^-1*g.k.N21;
    g.k.n1_bar = g.k.n1 - g.k.N12*g.k.N22^-1*g.k.n2;
    pe_bs.kinematic.Q11 = g.k.N11_bar^-1;  
    pe_bs.kinematic.x1_hat = pe_bs.kinematic.Q11*g.k.n1_bar; 

    % Initialization
    pe_bs.static.x2_hat = zeros(480,1); 
    pe_bs.kinematic.x2_hat = zeros(480,4);     

    % Static and Kinematic epoch wise parameters
    for i=1:a
        pe_bs.static.x2_hat(i) = (bs_lsa.static.N22{i})\...
                                 (bs_lsa.static.n2{i}-bs_lsa.static.N21{i}*pe_bs.static.x1_hat);
        
        warning_state = warning('off', 'all');% Store the current warning state
        pe_bs.kinematic.x2_hat(i,:) = ((bs_lsa.kinematic.N22{i})\...
                                      (bs_lsa.kinematic.n2{i}-bs_lsa.kinematic.N21{i}*pe_bs.kinematic.x1_hat))';  
        warning(warning_state);% Restore the warning state to its original state
    end

    % Updating parameters -- static pre-elimination and back substitution LSA
    pe_bs.static.amb = pe_bs.static.x1_hat(1:sat.no);
    pe_bs.static.ZWD = pe_bs.static.x1_hat(sat.no+1:sat.no+4);
    pe_bs.static.X = A.X + pe_bs.static.x1_hat(sat.no+5);
    pe_bs.static.Y = A.Y + pe_bs.static.x1_hat(sat.no+6);
    pe_bs.static.Z = A.Z + pe_bs.static.x1_hat(sat.no+7);
    pe_bs.static.clk = pe_bs.static.x2_hat/300; % dividing by speed of light in microseconds 

    %  Updating parameters -- kinematic pre-elimination and back substitution LSA
    pe_bs.kinematic.ZWD = pe_bs.kinematic.x1_hat(sat.no+1:sat.no+4);    
    pe_bs.kinematic.X = A.X +  pe_bs.kinematic.x2_hat(:,1);
    pe_bs.kinematic.Y = A.Y +  pe_bs.kinematic.x2_hat(:,2);
    pe_bs.kinematic.Z = A.Z +  pe_bs.kinematic.x2_hat(:,3);
    pe_bs.kinematic.clk =  pe_bs.kinematic.x2_hat(:,4)/300;% dividing by speed of light in microseconds 
    
end