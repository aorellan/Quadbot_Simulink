%Starting Point
L1 = upper_leg_length;
L2 = lower_leg_length;
    
offset = torso_length;

currentx = [0 torso_length+L1 0 -torso_length-L1];
currenty = [torso_length+L1 0 -torso_length-L1 0];
currentz = [-L2+.4 -L2+.4 -L2+.4 -L2+.4];

rotZ = [1/sqrt(2) -1/sqrt(2) 0 0;
        1/sqrt(2) 1/sqrt(2) 0 0;
        0 0 1 0;
        0 0 0 1];

currentxyz = [currentx;currenty;currentz;1 1 1 1];

currentxyz = rotZ * currentxyz;

currentx = currentxyz(1,:);

currenty = currentxyz(2,:);

currentz = currentxyz(3,:);

[oldPoint, oldAngles] = Leg4IK(currentx,currenty,currentz,L1,L2,offset);

InBetweenAngles = oldAngles; %I will use this many times so keeping this is important

currentx = [0 torso_length+L1 0 -torso_length-L1];
currenty = [torso_length+L1 0 -torso_length-L1 0];
currentz = [-L2 -L2 -L2 -L2];

currentxyz = [currentx;currenty;currentz;1 1 1 1];

currentxyz = rotZ * currentxyz;

currentx = currentxyz(1,:);

currenty = currentxyz(2,:);

currentz = currentxyz(3,:);

[oldPoint, oldAngles] = Leg4IK(currentx,currenty,currentz,L1,L2,offset);

StartingAngles = oldAngles; %I will use this many times so keeping this is important

oldPoint = [currentx;currenty;currentz];

Shiftxyz = [0 -0.4 0];

Shiftangle = [0 0 0];

[currentPoint, newAngles] = BodyIKFunct(oldPoint, Shiftangle,Shiftxyz,L1,L2,offset);

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,25);%50

jAngsL1 = [jAngsL1_old];

jAngsL2 = [jAngsL2_old];

jAngsL3 = [jAngsL3_old];

jAngsL4 = [jAngsL4_old];

oldAngles = newAngles;

oldPoint = currentPoint;

newAngles = [InBetweenAngles(1,:); oldAngles(2,:); oldAngles(3,:); oldAngles(4,:)];

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,15);%100

oldAngles = newAngles;

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

newAngles = [StartingAngles(1,:); oldAngles(2,:); oldAngles(3,:); oldAngles(4,:)];

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,15);%150

oldAngles = newAngles;

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

newAngles = [oldAngles(1,:); InBetweenAngles(2,:); oldAngles(3,:); oldAngles(4,:)];

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,15);%200

oldAngles = newAngles;

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

newAngles = [oldAngles(1,:); StartingAngles(2,:); oldAngles(3,:); oldAngles(4,:)];

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,15);

oldAngles = newAngles;

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

newAngles = [oldAngles(1,:); oldAngles(2,:); InBetweenAngles(3,:); oldAngles(4,:)];

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,15);

oldAngles = newAngles;

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

newAngles = [oldAngles(1,:); oldAngles(2,:); StartingAngles(3,:); oldAngles(4,:)];

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,15);

oldAngles = newAngles;

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

newAngles = [oldAngles(1,:); oldAngles(2,:); oldAngles(3,:); InBetweenAngles(4,:)];

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,15);

oldAngles = newAngles;

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

newAngles = [oldAngles(1,:); oldAngles(2,:); oldAngles(3,:); StartingAngles(4,:)];

[jAngsL1_old, jAngsL2_old, jAngsL3_old, jAngsL4_old] = ComputeStep(oldAngles,newAngles,15);

oldAngles = newAngles;

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

jAngsL1_old = jAngsL1;

jAngsL2_old = jAngsL2;

jAngsL3_old = jAngsL3;

jAngsL4_old = jAngsL4;

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

jAngsL1 = [jAngsL1;jAngsL1_old];

jAngsL2 = [jAngsL2;jAngsL2_old];

jAngsL3 = [jAngsL3;jAngsL3_old];

jAngsL4 = [jAngsL4;jAngsL4_old];

time = size(jAngsL4(:,1))

timeArray = zeros(time)

for i = 2:time
    timeArray(i) = i * 0.2;
end
  
jAngsL1 = [timeArray jAngsL1(:,2) jAngsL1(:,3) jAngsL1(:,4)]

jAngsL2 = [timeArray jAngsL2(:,2) jAngsL2(:,3) jAngsL2(:,4)]

jAngsL3 = [timeArray jAngsL3(:,2) jAngsL3(:,3) jAngsL3(:,4)]

jAngsL4 = [timeArray jAngsL4(:,2) jAngsL4(:,3) jAngsL4(:,4)]