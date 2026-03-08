function sat = visible_sat(a,b,m,n,data_used) % to find, plot and return the total no of visible satellite

    vis = zeros(a,b); 
    sat.no = 0;
    logical_array = isnan(data_used);

    for j=1:b
        k=0;
        for i=1:a
            if isnan(data_used(i,j))
                vis(i,j) = NaN; 
            else 
                vis(i,j) = j;
            end

            if logical_array(i,j)==1
                k=k+1;
            end
        end
        if(k<480)
            sat.no = sat.no + 1;
            sat.pos(sat.no) = j;
        end
    end

    disp(['The total Number of satellites visible is ' num2str(sat.no)]);
    disp(['Visible satellite are ' num2str(sat.pos)]);
    disp('');

    % plot for Satellite Visibility
    figure
    plot(vis);
    grid on
    xlabel("GPS time of day(seconds)")
    ylabel("GPS satellite PRN")

end