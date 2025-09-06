%This is an implementation of the creep gait, moving forward is only done
%when all legs are on ground



L1 = upper_leg_length;
L2 = lower_leg_length;
    
offset = torso_length;

rotZ = [1/sqrt(2) -1/sqrt(2) 0 0;
        1/sqrt(2) 1/sqrt(2) 0 0;
        0 0 1 0;
        0 0 0 1];


%Start points
currentx = [0 torso_length+L1 0 -torso_length-L1];
currenty = [torso_length+L1 0 -torso_length-L1 0];
currentz = [-L2 -L2 -L2 -L2];

currentxyz = [currentx;currenty;currentz;1 1 1 1];

currentxyz = rotZ * currentxyz;

currentx = currentxyz(1,:);

currenty = currentxyz(2,:);

currentz = currentxyz(3,:);

[oldPoint, oldAngles] = Leg4IK(currentx,currenty,currentz,L1,L2,offset);

StartingAngles = oldAngles;

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,oldAngles,1);%50

jAngsL1 = [jAngsL1_old];

jAngsL2 = [jAngsL2_old];

jAngsL3 = [jAngsL3_old];

jAngsL4 = [jAngsL4_old];


Shiftangle = [0 0 pi/2];


currentPoint = oldPoint;

cycles = 6;
cycle_start = 1;

BodyShift = [0 0.3 0];

Shiftxyz = BodyShift;

Shiftxyz2 = BodyShift *2;
%Movement order for the legs, changes depending on how the quadbot is moving in +X,-X or +Y,-Y
leg_order = [1 2 3 4];
if(abs(BodyShift(2)) >= abs(BodyShift(1)))
    if(BodyShift(2) > 0)
        leg_order = [3 2 4 1];
    else
        leg_order = [1 4 2 3];
    end
else
    if(BodyShift(1) > 0)
        leg_order = [4 3 1 2];
    else
        leg_order = [2 1 3 4];
    end
end


for i = 1:cycles*2
    
    if(mod(i,3) == 0)
        Shiftxyz = Shiftxyz * 2%Changes the distance moved for each leg to two times the shift value

        currentPoint(3,:) = [-0.42 -0.42 -0.42 -0.42];

        [oldPoint,newAngles] = Leg4IK(currentPoint(1,:),currentPoint(2,:),currentPoint(3,:),L1,L2,offset);
        

        [jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,25);%50


        oldAngles = newAngles;

        jAngsL1 = [jAngsL1;jAngsL1_old];

        jAngsL2 = [jAngsL2;jAngsL2_old];

        jAngsL3 = [jAngsL3;jAngsL3_old];

        jAngsL4 = [jAngsL4;jAngsL4_old];

    end


    for f = 1:6
        currentPoint = oldPoint;


        if(mod(i,2) ==1)
            if f <=3
                    if(mod(f,3) == 0)
                        currentPoint(3,leg_order(1)) = -0.4370;%currentPoint(3,3) - 0.15;
                    elseif(mod(f,3) == 1)
                        currentPoint(3,leg_order(1)) = -0.28;%currentPoint(3,3) + 0.1;
                    elseif(mod(f,3) == 2)
                        currentPoint(:,leg_order(1)) = oldPoint(:,leg_order(1)) + [transpose(Shiftxyz);0];
                    end
            else
                    if(mod(f,3) == 0)
                        currentPoint(3,leg_order(2)) = -0.4370;%currentPoint(3,2) - 0.15;
                    elseif(mod(f,3) == 1)
                        currentPoint(3,leg_order(2)) = -0.28;%currentPoint(3,2) + 0.1;
                    elseif(mod(f,3) == 2)
                        currentPoint(:,leg_order(2)) = oldPoint(:,leg_order(2)) + [transpose(Shiftxyz);0];
                    end
            end
        else
            if f <=3
                    if(mod(f,3) == 0)
                        currentPoint(3,leg_order(3)) = -0.4370;%currentPoint(3,4) - 0.15;
                    elseif(mod(f,3) == 1)
                        currentPoint(3,leg_order(3)) = -0.28;%currentPoint(3,4) + 0.1;
                    elseif(mod(f,3) == 2)
                        currentPoint(:,leg_order(3)) = oldPoint(:,leg_order(3)) + [transpose(Shiftxyz2);0];
                    end
            else
                    if(mod(f,3) == 0)
                        currentPoint(3,leg_order(4)) = -0.4370;%currentPoint(3,1) - 0.15;
                    elseif(mod(f,3) == 1)
                        currentPoint(3,leg_order(4)) = -0.28;%currentPoint(3,1) + 0.1;
                    elseif(mod(f,3) == 2)
                        currentPoint(:,leg_order(4)) = oldPoint(:,leg_order(4)) + [transpose(Shiftxyz2);0];
                    end
            end
        end
        
        currentPoint

        [oldPoint,newAngles] = Leg4IK(currentPoint(1,:),currentPoint(2,:),currentPoint(3,:),L1,L2,offset);
     
        
        [jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,25);%50

        oldAngles = newAngles;

        jAngsL1 = [jAngsL1;jAngsL1_old];

        jAngsL2 = [jAngsL2;jAngsL2_old];

        jAngsL3 = [jAngsL3;jAngsL3_old];

        jAngsL4 = [jAngsL4;jAngsL4_old];

    end

    [currentPoint, newAngles] = BodyIKFunct(oldPoint, Shiftangle,BodyShift,L1,L2,offset);

    [jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,25);%50

    oldPoint = currentPoint

    oldAngles = newAngles;

    jAngsL1 = [jAngsL1;jAngsL1_old];
         
    jAngsL2 = [jAngsL2;jAngsL2_old];
         
    jAngsL3 = [jAngsL3;jAngsL3_old];
         
    jAngsL4 = [jAngsL4;jAngsL4_old];


end



time = size(jAngsL4(:,1));

timeArray = zeros(time);

for i = 2:time
    timeArray(i) = i * 0.2;
end
  
jAngsL1 = [timeArray jAngsL1(:,2) jAngsL1(:,3) jAngsL1(:,4)];

jAngsL2 = [timeArray jAngsL2(:,2) jAngsL2(:,3) jAngsL2(:,4)];

jAngsL3 = [timeArray jAngsL3(:,2) jAngsL3(:,3) jAngsL3(:,4)];

jAngsL4 = [timeArray jAngsL4(:,2) jAngsL4(:,3) jAngsL4(:,4)];