function [jAngsL1, jAngsL2, jAngsL3, jAngsL4] = ComputeStep(LegsStart,LegsEnd, time)
%COMPUTESTEP Summary of this function goes here
%   Detailed explanation goes here
    Diff = [zeros(4,1) LegsEnd-LegsStart]
    
    Diff = Diff/time;
    
    jAngsL1 = zeros(time,4);
    jAngsL2 = zeros(time,4);
    jAngsL3 = zeros(time,4);
    jAngsL4 = zeros(time,4);
    
    jAngsL1(1,:) = [0 LegsStart(1,:)];
    jAngsL2(1,:) = [0 LegsStart(2,:)];
    jAngsL3(1,:) = [0 LegsStart(3,:)];
    jAngsL4(1,:) = [0 LegsStart(4,:)];
    
    for(i = 1:time-1)
        jAngsL1(i+1,:) = jAngsL1(i,:) + Diff(1,:);
        jAngsL2(i+1,:) = jAngsL2(i,:) + Diff(2,:);
        jAngsL3(i+1,:) = jAngsL3(i,:) + Diff(3,:);
        jAngsL4(i+1,:) = jAngsL4(i,:) + Diff(4,:);

    end
end

