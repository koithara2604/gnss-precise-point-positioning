function formal_SD(a,b,sigma_k,time,LSA,topo_centric,sat)

    % kinematic
    sigma_kinematic = zeros(a,3);
    for i=1:a
        q = (sat.no+5)+4*(i-1);
        z = (sat.no+7)+4*(i-1);
        Q_t = topo_centric.R *  LSA.kinematic.Q_xx(q:z,q:z) * topo_centric.R';
        sigma_kinematic(i,1) = sqrt(Q_t(1,1))*1000;
        sigma_kinematic(i,2) = sqrt(Q_t(2,2))*1000;
        sigma_kinematic(i,3) = sqrt(Q_t(3,3))*1000;
    end

    % Plot the Formal Standard Deviations for kinematic coordinates
    figure
    plot(time,sigma_kinematic(:,1),'r');
    hold on
    plot(time,sigma_kinematic(:,2),'b');
    hold on
    plot(time,sigma_kinematic(:,3),'y');
    xlabel("GPS time of day [seconds]");
    ylabel("Standard Deviation [mm]");
    legend("North","East","Up");

    % static
    Q_t = topo_centric.R * LSA.static.Q_xx(23:25,23:25) * topo_centric.R';
    sigma_static(1) = sqrt(Q_t(1,1))*100;
    sigma_static(2) = sqrt(Q_t(2,2))*100;
    sigma_static(3) = sqrt(Q_t(3,3))*100;
    
    disp("Formal Standard Deviations of Static topocentric co-ordinate as a function of time:");
    disp("North:  "+ sigma_static(1) +" cm");
    disp("East:   "+ sigma_static(2) +" cm");
    disp("Up:     "+ sigma_static(3)+" cm");
    disp(' ');

    % Plot Clock error
    figure
    d_s = detrend(LSA.static.clk);
    d_k = detrend(LSA.kinematic.clk);
    plot(time,d_s, 'k');
    hold on
    plot(time,d_k,'r');
    xlabel("GPS time of day [seconds]")
    ylabel("Linearly detrended rec. Clock error [m]")
    legend("Static","Kinematic");
    
end




