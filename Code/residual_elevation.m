function residual_elevation(elevation, LSA)

    % Plot for Static code residual
    figure 
    plot(elevation/pi*180, LSA.residual.code.static);
    grid on;
    xlabel('Elevation angle [deg]');
    ylabel('Code residuals [m]');
    title('Static')
    ylim([-8 8])  

    % Plot for Static phase residual
    figure
    plot(elevation/pi*180, LSA.residual.phase.static);
    grid on;
    xlabel('Elevation angle [deg]');
    ylabel('Carrier Phase residuals[m]');
    title('Static')
    ylim([-0.05 0.05]) 

    % Plot for Kinematic code residual
    figure
    plot(elevation/pi*180,LSA.residual.code.kinematic);
    grid on;
    xlabel('Elevation angle[deg]');
    ylabel('Code residuals [m]');
    title('Kinematic')
    ylim([-8 8])       

    % Plot for Kinematic phase residual
    figure
    plot(elevation/pi*180,LSA.residual.phase.kinematic);
    grid on;
    xlabel('Elevation angle [deg]');
    ylabel('Carrier Phase residuals [m]');
    title('Kinematic')
    ylim([-0.04 0.04])

end
