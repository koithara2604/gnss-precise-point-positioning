function standard = coordinate_components(topo_centric,time)
       
    % Static
    % Mean Value
    average.static(1) = mean(topo_centric.static(1,:));
    average.static(2) = mean(topo_centric.static(2,:));
    average.static(3) = mean(topo_centric.static(3,:));
    % Standard Deviation
    standard.static(1) = std(topo_centric.static(1,:));
    standard.static(2) = std(topo_centric.static(2,:));
    standard.static(3) = std(topo_centric.static(3,:));
    % RMSE
    rmse.static(1) = rms(topo_centric.static(1,:));
    rmse.static(2) = rms(topo_centric.static(2,:));
    rmse.static(3) = rms(topo_centric.static(3,:));
    
    % Kinematic 
    % Mean Value
    average.kinematic(1) = mean(topo_centric.kinematic(1,:)*100);
    average.kinematic(2) = mean(topo_centric.kinematic(2,:)*100);
    average.kinematic(3) = mean(topo_centric.kinematic(3,:)*100);
    % Standard Deviation
    standard.kinematic(1) = std(topo_centric.kinematic(1,:)*100);
    standard.kinematic(2) = std(topo_centric.kinematic(2,:)*100);
    standard.kinematic(3) = std(topo_centric.kinematic(3,:)*100);
     % RMSE
    rmse.kinematic(1) = rms(topo_centric.kinematic(1,:)*100);
    rmse.kinematic(2) = rms(topo_centric.kinematic(2,:)*100);
    rmse.kinematic(3) = rms(topo_centric.kinematic(3,:)*100);
    
    % Plotting the Kinematic co-ordinate's RMSE, mean value and SD
    figure
    plot(time,topo_centric.kinematic(1,:),'b')
    hold on
    plot(time,topo_centric.kinematic(2,:),'r')
    hold on
    plot(time,topo_centric.kinematic(3,:),'g')
    xlabel("Epochs")
    ylabel("North East Up Co-ordinates (m)")
    ylim([-0.08 0.08])
    legend("North","East","Up");

    disp("Kinematic co-ordinate components as a function of time:");
    disp("North: Mean Value= "+average.kinematic(1)+" cm, RMSE = "+rmse.kinematic(1)+" cm, SD = "+standard.kinematic(1)+" cm")
    disp("East: Mean Value= "+ average.kinematic(2)+" cm, RMSE = "+rmse.kinematic(2)+" cm, SD = "+standard.kinematic(2)+" cm");
    disp("Up: Mean Value= "+average.kinematic(3)+" cm, RMSE = " +rmse.kinematic(3)+" cm, SD = "+standard.kinematic(3)+" cm");
    disp(' ');
end
