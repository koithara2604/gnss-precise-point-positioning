function DOP_values(a,b,azimuth,elevation) % DOP values for the visible satellite

    % intialization of the DOP values to zero
    GDOP = zeros(a,1); 
    PDOP = zeros(a,1); 
    HDOP = zeros(a,1); 
    VDOP = zeros(a,1);        

    for i=1:a
        A_topo = [(-cos(azimuth(i,:)).*cos(elevation(i,:)))' (-sin(azimuth(i,:)).*cos(elevation(i,:)))'...
                  (-sin(elevation(i,:)))' ones(32,1) ]; % Position, clock part of design matrix in topocentric frame 
        A_topo(isnan(A_topo(:,1)),:) = []; % removing satellites with no data
        Q = (A_topo' * A_topo)^-1; % Topocentric cofactor matrix     
        GDOP(i) = sqrt(Q(1,1)+Q(2,2)+Q(3,3)+Q(4,4));
        PDOP(i) = sqrt(Q(1,1)+Q(2,2)+Q(3,3));
        HDOP(i) = sqrt(Q(1,1)+Q(2,2));
        VDOP(i) = sqrt(Q(3,3));
    end    

    % Plot for Dilution of Precision
    figure
    plot(GDOP,'r')
    grid on
    hold on
    plot(PDOP,'b')
    hold on
    plot(HDOP,'c')
    hold on
    plot(VDOP,'g') 
    xlabel("GPS time of day (seconds)")
    ylabel("Dilution of Precision (DOP)")
    legend("GDOP","PDOP","HDOP","VDOP")

end