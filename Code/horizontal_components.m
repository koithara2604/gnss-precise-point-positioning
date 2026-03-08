function topo_centric = horizontal_components(A,LSA)
    mag = sqrt(A.X^2 + A.Y^2 +A.Z^2);
    long_r = atan2(A.Y,A.X); % longitude in radians
    long =long_r*180/pi; % longitude in degrees
    lat_r = asin(A.Z/mag); % latitude in radians
    lat = lat_r*180/pi; % latitude in degrees

    disp("Latitude and Longitude of Reciever co-ordinate [ " + A.X + ";" + A.Y + ";" + A.X + " ] in degrees are " +lat+ " and " + long);
    disp(' ');

    topo_centric.R = [-sind(lat)*cosd(long) -sind(lat)*sind(long) cosd(lat);...
                      -sind(long)            cosd(long)            0;...
                      cosd(lat)*cosd(long)   cosd(lat)*sind(long) sind(lat)];
    
    topo_centric.static = topo_centric.R*[LSA.static.X - A.X;...
                                          LSA.static.Y - A.Y;... 
                                          LSA.static.Z - A.Z];
    
    topo_centric.kinematic = topo_centric.R*[(LSA.kinematic.X - A.X)';...
                                             (LSA.kinematic.Y - A.Y)';...
                                             (LSA.kinematic.Z - A.Z)'];

    % Plotting the Horizontal components of kinematic co-ordinates
    figure
    scatter(topo_centric.static(2,:),topo_centric.static(1,:),'r.');
    hold on
    scatter(topo_centric.kinematic(2,:),topo_centric.kinematic(1,:),'k.');
    xlabel("East[m]")
    ylabel("North[m]")
    legend("Static","Kinematic")

end