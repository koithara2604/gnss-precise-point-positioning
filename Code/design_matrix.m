function A_matrix = design_matrix(a,b,m,n,E_dist,S,data_used,sat,azimuth, elevation,OMC_C,OMC_P,ZWD,A)
    
    % Initialization
    c_epoch.A_static = cell(480,1); % design matrix - static
    c_epoch.A_kinematic = cell(480,1); % design matrix - kinematic
    c_epoch.P_elements = cell(480,1);% weight matrix
    c_epoch.P_elements_initial = cell(480,1); 
    c_epoch.l = cell(480,1); % Observation matrix
    c_epoch.a_0 = cell(480,1); % Initial value
    elevation_P = cell(480,1);

    for i=1:a  
        c_epoch.sat_no = sum(~isnan(S.XK(i,:))); %no of visible satellites at the current epoch
        
        %Initialization ambiguity matrices
        c_epoch.A_amb_p = zeros(c_epoch.sat_no,sat.no);
        c_epoch.A_amb_c = zeros(c_epoch.sat_no,sat.no);
       
        % Ambiguity matrix for phase
        k=1;
        for j = 1:sat.no
            if ~isnan(S.XK(i,j))
                c_epoch.A_amb_p(k,j) = 1;
                k=k+1;
            end
        end
        
        % Position matrix of code and phase
        c_epoch.A_pos = [S.XK(i,:)' S.YK(i,:)' S.ZK(i,:)'];
        c_epoch.A_pos(isnan(c_epoch.A_pos(:,1)),:) = []; %removing satellites with no data
           
        % Clock error matrix for static-code and phase
        c_epoch.A_clk = zeros(c_epoch.sat_no,a);
        c_epoch.A_clk(:,i) = ones(c_epoch.sat_no,1);
        
        % Position-clock error matrix for kinematic-code and phase
        c_epoch.A_pos_clk_k = zeros(c_epoch.sat_no, 480*4);
        c_epoch.A_pos_clk_k(:,4*i-3:4*i) = [c_epoch.A_pos ones(c_epoch.sat_no,1)];
        
        % Mapping function matrix(ZWD)
        c_epoch.A_tro = zeros(sat.no,4);
        c_epoch.A_tro(:,ceil(i/120)) = ZWD(i,:)';
        c_epoch.A_tro(isnan(c_epoch.A_tro(:,ceil(i/120))),:) = []; 
        
        % Static and kinematic design matrix
        c_epoch.A_static{i} = [c_epoch.A_amb_c c_epoch.A_tro c_epoch.A_pos c_epoch.A_clk;...
                               c_epoch.A_amb_p c_epoch.A_tro c_epoch.A_pos c_epoch.A_clk];
        c_epoch.A_kinematic{i} = [c_epoch.A_amb_c c_epoch.A_tro c_epoch.A_pos_clk_k;...
                                  c_epoch.A_amb_p c_epoch.A_tro c_epoch.A_pos_clk_k];
        
        % Elevation for each epoch to determine weight matrix
        c_epoch.ele = elevation(i,:);
        c_epoch.ele(:,isnan(c_epoch.ele(1,:))) = []; 
        elevation_P{i} = [c_epoch.ele';c_epoch.ele'];
        c_epoch.P_elements{i} = [sin(c_epoch.ele.^2)./(3^2),sin(c_epoch.ele.^2)./(0.003^2)]';    
            
        % used identical standard deviation for code and phase observations
        c_epoch.P_elements_initial{i}=[sin(c_epoch.ele.^2)./(3^2),sin(c_epoch.ele.^2)./(3^2)]';
        
        % Observation matrix for each epoch
        c_epoch.OMC_C = OMC_C(i,:);
        c_epoch.OMC_C(:,isnan(c_epoch.OMC_C(1,:))) = [];
        c_epoch.OMC_P = OMC_P (i,:);
        c_epoch.OMC_P (:,isnan(c_epoch.OMC_P (1,:))) = [];
        
        c_epoch.l{i} = [c_epoch.OMC_C';c_epoch.OMC_P'];
            
        % Initial values at each epoch
        c_epoch.E_dist = E_dist(i,:);
        c_epoch.E_dist(:,isnan(c_epoch.E_dist(1,:))) = []; 
        c_epoch.a_0{i} = [c_epoch.E_dist';c_epoch.E_dist'];
    end

     % Updatation Step
     % Matrix format
     A_matrix.static = cell2mat(c_epoch.A_static); % static design matrix
     A_matrix.kinematic = cell2mat(c_epoch.A_kinematic); % kinematic design matrix
     A_matrix.P_elements =(c_epoch.P_elements);
     A_matrix.P = diag(cell2mat(A_matrix.P_elements)); % weight matrix
     A_matrix.l = cell2mat(c_epoch.l); % observation matrix
     A_matrix.a_0 = cell2mat(c_epoch.a_0); % initial values
     % cell format
     A_matrix.static_c = c_epoch.A_static;
     A_matrix.kinematic_c = c_epoch.A_kinematic;
     A_matrix.l_c = c_epoch.l;
     A_matrix.a_0_c = c_epoch.a_0;

end
     