function ambiguity(LSA,time)

    % plotting ambiguities
    figure
    bar([LSA.static.amb LSA.kinematic.amb]);
    legend("Static", "Kinematic");
    xlabel("PRN")
    ylabel("Ionosphere-free carrier phase ambiguities [m]")
    
    % ZWD 
    % Static
    zwds(1:120) = LSA.static.ZWD(1);
    zwds(121:240) = LSA.static.ZWD(2);
    zwds(241:360) = LSA.static.ZWD(3);
    zwds(361:480) = LSA.static.ZWD(4);
    % Kinematic
    zwdk(1:120) = LSA.kinematic.ZWD(1);
    zwdk(121:240) = LSA.kinematic.ZWD(2);
    zwdk(241:360) = LSA.kinematic.ZWD(3);
    zwdk(361:480) = LSA.kinematic.ZWD(4);

    % Plotting the ZWD
    figure
    plot(time,zwds);
    hold on
    plot(time,zwdk);
    xlabel("GPS time of day [seconds]")
    ylabel("Tropospheric ZWD [m]")
    legend("Static", "Kinematic");

end
