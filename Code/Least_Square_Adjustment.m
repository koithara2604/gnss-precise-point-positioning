function LSA = Least_Square_Adjustment(a,b,A_matrix,A,sat,OMC_C,OMC_P,ZWD)

    % Co-Factor matrix of Static and Kinematic
    LSA.static.Q_xx = inv(A_matrix.static'*A_matrix.P*A_matrix.static);
    LSA.kinematic.Q_xx = inv(A_matrix.kinematic'*A_matrix.P*A_matrix.kinematic);  

    % delta x of Static and Kinematic
    delta_x.s = (A_matrix.static'*A_matrix.P*A_matrix.static)\(A_matrix.static'*A_matrix.P*A_matrix.l);
    delta_x.k = (A_matrix.kinematic'*A_matrix.P*A_matrix.kinematic)\(A_matrix.kinematic'*A_matrix.P*A_matrix.l);

    % residuals of Static and Kinematic
    LSA.residual.static = A_matrix.static*delta_x.s-A_matrix.l;
    LSA.residual.kinematic = A_matrix.kinematic*delta_x.k-A_matrix.l;    

    % Initialization of the Code and carrier phase residual
    %Static
    LSA.residual.code.static = nan(a,sat.no);
    LSA.residual.phase.static = nan(a,sat.no);
    % Kinematic
    LSA.residual.code.kinematic = nan(a,sat.no);
    LSA.residual.phase.kinematic = nan(a,sat.no);

    % Computing Code and carrier phase residual of Static and Kinematic
    x = 0;
    for i = 1:a
        r = find(~isnan(OMC_C(i,:)));
        d = size(r,2);
        % Static
        LSA.residual.code.static(i,r) = LSA.residual.static(x+1:x+d);     
        LSA.residual.phase.static(i,r) = LSA.residual.static(x+d+1:x+d*2);   
        % Kinematic
        LSA.residual.code.kinematic(i,r)= LSA.residual.kinematic(x+1:x+d);     
        LSA.residual.phase.kinematic(i,r) = LSA.residual.kinematic(x+d+1:x+d*2); 
        x=x+2*d;
    end   
    
    %x_hat values for static parameters
    LSA.static.delta_x = delta_x.s;
    LSA.static.amb = LSA.static.delta_x(1:sat.no);
    LSA.static.ZWD = LSA.static.delta_x(sat.no+1:sat.no+4);
    LSA.static.X = A.X + LSA.static.delta_x(sat.no+5);
    LSA.static.Y = A.Y + LSA.static.delta_x(sat.no+6);
    LSA.static.Z = A.Z + LSA.static.delta_x(sat.no+7);
    LSA.static.clk = LSA.static.delta_x(sat.no+8:end)/300; % dividing by speed of light in microseconds    

    %x_hat values for kinematic parameters  
    LSA.kinematic.delta_x = delta_x.k;
    LSA.kinematic.amb = LSA.kinematic.delta_x(1:sat.no);
    LSA.kinematic.ZWD = LSA.kinematic.delta_x(sat.no+1:sat.no+4);    
    LSA.kinematic.X = A.X + LSA.kinematic.delta_x(sat.no+5:4:end);
    LSA.kinematic.Y = A.Y + LSA.kinematic.delta_x(sat.no+6:4:end);
    LSA.kinematic.Z = A.Z + LSA.kinematic.delta_x(sat.no+7:4:end);
    LSA.kinematic.clk = LSA.kinematic.delta_x(sat.no+8:4:end)/300;%dividing by speed of light in microseconds
    
end


