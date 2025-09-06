L1 = upper_leg_length
L2 = lower_leg_length
    
offset = torso_length

FixedAngle = [0 0/18 0/18] %X Y Z

preprocess = [cos(FixedAngle(1,1)) sin(FixedAngle(1,1)) cos(FixedAngle(1,2)) sin(FixedAngle(1,2)) cos(FixedAngle(1,3)) sin(FixedAngle(1,3));]


FixedNewRot = [1 0 0 0;
               0 preprocess(1,1) -preprocess(1,2) 0;
               0 preprocess(1,2) preprocess(1,1) 0;
               0 0 0 1]; %Rot in X
FixedNewRot = [preprocess(1,3) 0 preprocess(1,4) 0;
               0 1 0 0;
               -preprocess(1,4) 0 preprocess(1,3) 0;
               0 0 0 1] * FixedNewRot; %Rot in Y
FixedNewRot = [preprocess(1,5) -preprocess(1,6) 0 0;
               preprocess(1,6) preprocess(1,5) 0 0;
               0 0 1 0;
               0 0 0 1] * FixedNewRot; %Rot in Z

angleL1 = [0 0 0] %X Y Z
angleL2 = [0 0 0]
angleL3 = [0 0 0]
angleL4 = [0 0 0]
Legangle = [angleL1; angleL2; angleL3; angleL4]


PStartx = [0 torso_length+L1 0 -torso_length-L1]
PStarty = [torso_length+L1 0 -torso_length-L1 0]
PStartz = [-L2 -L2 -L2 -L2]
%Effectively this is 0 0 0

Pstartxyz = [PStartx;PStarty;PStartz;1 1 1 1]

rotZ = [1/sqrt(2) -1/sqrt(2) 0 0;
        1/sqrt(2) 1/sqrt(2) 0 0;
        0 0 1 0;
        0 0 0 1]
Pstartxyz = rotZ * Pstartxyz

PStartx = Pstartxyz(1,:)

PStarty = Pstartxyz(2,:)

PStartz = Pstartxyz(3,:)

Bodyxyz = [0 0.2 0]%This represents a movement in the y direction by 20 cm

%Basic limitations on the inputs for the body movement
if(Bodyxyz(3) > L2 + L1)%Can not be taller that the legs lengths combined
    Bodyxyz(3) = L2 + L1
end
if(Bodyxyz(2) > offset)%Can not move farther that the centre to one of the legs
    Bodyxyz(2) = offset
end
if(Bodyxyz(1) > offset)
    Bodyxyz(1) = offset
end
if(Bodyxyz(2) < -offset)
    Bodyxyz(2) = -offset
end
if(Bodyxyz(1) < -offset)
    Bodyxyz(1) = -offset
end

%Body movment calculated as placing the leg on the point shifted from the original starting point
Pnewx = [PStartx(1)-Bodyxyz(1) PStartx(2)-Bodyxyz(1) PStartx(3)-Bodyxyz(1) PStartx(4)-Bodyxyz(1)]
Pnewy = [PStarty(1)-Bodyxyz(2) PStarty(2)-Bodyxyz(2) PStarty(3)-Bodyxyz(2) PStarty(4)-Bodyxyz(2)]
Pnewz = [PStartz(1)-Bodyxyz(3) PStartz(2)-Bodyxyz(3) PStartz(3)-Bodyxyz(3) PStartz(4)-Bodyxyz(3)]

%This will create the points for the start point of the leg and output it onto a graph
[Leg1Start,Leg2Start,Leg3Start,Leg4Start, LegsStart] = Copy_of_Leg4IK(PStartx,PStarty,PStartz,L1,L2,offset)

Bodyxyz = [0 0 0]

line(Leg1Start(1,:),Leg1Start(2,:),Leg1Start(3,:), 'DisplayName', "StartLeg 1",'LineStyle','--')
line(Leg2Start(1,:),Leg2Start(2,:),Leg2Start(3,:), 'DisplayName', "StartLeg 2",'LineStyle','--')
line(Leg3Start(1,:),Leg3Start(2,:),Leg3Start(3,:), 'DisplayName', "StartLeg 3",'LineStyle','--')
line(Leg4Start(1,:),Leg4Start(2,:),Leg4Start(3,:), 'DisplayName', "StartLeg 4",'LineStyle','--')

line([0 Leg1Start(1,1)],[0 Leg1Start(2,1)],[0 Leg1Start(3,1)], 'DisplayName', "null",'LineStyle','--')
line([0 Leg2Start(1,1)],[0 Leg2Start(2,1)],[0 Leg2Start(3,1)], 'DisplayName', "null",'LineStyle','--')
line([0 Leg3Start(1,1)],[0 Leg3Start(2,1)],[0 Leg3Start(3,1)], 'DisplayName', "null",'LineStyle','--')
line([0 Leg4Start(1,1)],[0 Leg4Start(2,1)],[0 Leg4Start(3,1)], 'DisplayName',"null",'LineStyle','--')

%This will create the points for the end point of the leg and output it onto a graph
[Leg1End,Leg2End,Leg3End,Leg4End, LegsEnd] = Leg4IKAngle(Pnewx,Pnewy,Pnewz,FixedNewRot,L1,L2,offset)

line(Leg1End(1,:)+Bodyxyz(1),Leg1End(2,:)+Bodyxyz(2),Leg1End(3,:)+Bodyxyz(3), 'DisplayName', "EndLeg 1")
line(Leg2End(1,:)+Bodyxyz(1),Leg2End(2,:)+Bodyxyz(2),Leg2End(3,:)+Bodyxyz(3), 'DisplayName', "EndLeg 2")
line(Leg3End(1,:)+Bodyxyz(1),Leg3End(2,:)+Bodyxyz(2),Leg3End(3,:)+Bodyxyz(3), 'DisplayName', "EndLeg 3")
line(Leg4End(1,:)+Bodyxyz(1),Leg4End(2,:)+Bodyxyz(2),Leg4End(3,:)+Bodyxyz(3), 'DisplayName', "EndLeg 4")

line([Bodyxyz(1) Leg1End(1,1)+Bodyxyz(1)],[Bodyxyz(2) Leg1End(2,1)+Bodyxyz(2)],[Bodyxyz(3) Leg1End(3,1)+Bodyxyz(3)], 'DisplayName', "null")
line([Bodyxyz(1) Leg2End(1,1)+Bodyxyz(1)],[Bodyxyz(2) Leg2End(2,1)+Bodyxyz(2)],[Bodyxyz(3) Leg2End(3,1)+Bodyxyz(3)], 'DisplayName', "null")
line([Bodyxyz(1) Leg3End(1,1)+Bodyxyz(1)],[Bodyxyz(2) Leg3End(2,1)+Bodyxyz(2)],[Bodyxyz(3) Leg3End(3,1)+Bodyxyz(3)], 'DisplayName', "null")
line([Bodyxyz(1) Leg4End(1,1)+Bodyxyz(1)],[Bodyxyz(2) Leg4End(2,1)+Bodyxyz(2)],[Bodyxyz(3) Leg4End(3,1)+Bodyxyz(3)], 'DisplayName',"null")
legend()
view(3)

%The following code is to create a series of angles that can be ran on the simulation quadbottest3.slx
Diff = [zeros(4,1) LegsEnd-LegsStart];%Creates the different between the joint angles from the end to the start position for each leg
Diff = Diff/50%This is to make the value into 50 chunks

jAngsL1 = zeros(50,4);%Creates the array in the correct format of TIME,Angle1,Angle2,Angle3
jAngsL2 = zeros(50,4);
jAngsL3 = zeros(50,4);
jAngsL4 = zeros(50,4);

jAngsL1(1,:) = [0 LegsStart(1,:)];%Inserts the first starting angles at time 0
jAngsL2(1,:) = [0 LegsStart(2,:)];
jAngsL3(1,:) = [0 LegsStart(3,:)];
jAngsL4(1,:) = [0 LegsStart(4,:)];

for(i = 1:49)%Runs until the end angles are reached
    jAngsL1(i+1,:) = jAngsL1(i,:) + Diff(1,:);
    jAngsL2(i+1,:) = jAngsL2(i,:) + Diff(2,:);
    jAngsL3(i+1,:) = jAngsL3(i,:) + Diff(3,:);
    jAngsL4(i+1,:) = jAngsL4(i,:) + Diff(4,:);
    jAngsL1(i+1,1) = i*0.2;%Increases the time by 0.2 seconds per "frame"
    jAngsL2(i+1,1) = i*0.2;
    jAngsL3(i+1,1) = i*0.2;
    jAngsL4(i+1,1) = i*0.2;
end

