function [endpoints, angles] = BodyIKFunct(startPoint,angle, xyz, L1, L2, offset)
%BODYIKFUNCT Summary of this function goes here
%   Detailed explanation goes here

FixedAngle = [0 0/18 0/18]; %X Y Z

    preprocess = [cos(FixedAngle(1,1)) sin(FixedAngle(1,1)) cos(FixedAngle(1,2)) sin(FixedAngle(1,2)) cos(FixedAngle(1,3)) sin(FixedAngle(1,3));];


FixedNewRot = [1 0 0 0;0 preprocess(1,1) -preprocess(1,2) 0;0 preprocess(1,2) preprocess(1,1) 0;0 0 0 1]; %Rot in X
FixedNewRot = [preprocess(1,3) 0 preprocess(1,4) 0;0 1 0 0;-preprocess(1,4) 0 preprocess(1,3) 0;0 0 0 1] * FixedNewRot; %Rot in Y
FixedNewRot = [preprocess(1,5) -preprocess(1,6) 0 0;preprocess(1,6) preprocess(1,5) 0 0;0 0 1 0;0 0 0 1] * FixedNewRot; %Rot in Z

angleL1 = [0 0 0]; %X Y Z
angleL2 = [0 0 0];
angleL3 = [0 0 0];
angleL4 = [0 0 0];
Legangle = [angleL1; angleL2; angleL3; angleL4];


PStartx = startPoint(1,:);
PStarty = startPoint(2,:);
PStartz = startPoint(3,:);
%Effectively this is 0 0 0
Bodyxyz = xyz;


if(Bodyxyz(3) > L2 + L1)
    Bodyxyz(3) = L2 + L1;
end
if(Bodyxyz(2) > offset)
    Bodyxyz(2) = offset;
end
if(Bodyxyz(1) > offset)
    Bodyxyz(1) = offset;
end
if(Bodyxyz(2) < -offset)
    Bodyxyz(2) = -offset;
end
if(Bodyxyz(1) < -offset)
    Bodyxyz(1) = -offset;
end


Pnewx = [PStartx(1)-Bodyxyz(1) PStartx(2)-Bodyxyz(1) PStartx(3)-Bodyxyz(1) PStartx(4)-Bodyxyz(1)];
Pnewy = [PStarty(1)-Bodyxyz(2) PStarty(2)-Bodyxyz(2) PStarty(3)-Bodyxyz(2) PStarty(4)-Bodyxyz(2)];
Pnewz = [PStartz(1)-Bodyxyz(3) PStartz(2)-Bodyxyz(3) PStartz(3)-Bodyxyz(3) PStartz(4)-Bodyxyz(3)];

Pnew = [Pnewx;Pnewy;Pnewz;1 1 1 1]

% [Leg1Start,Leg2Start,Leg3Start,Leg4Start, LegsStart] = Leg4IK(PStartx,PStarty,PStartz,L1,L2,offset)
% 
% line(Leg1Start(1,:),Leg1Start(2,:),Leg1Start(3,:), 'DisplayName', "StartLeg 1",'LineStyle','--')
% line(Leg2Start(1,:),Leg2Start(2,:),Leg2Start(3,:), 'DisplayName', "StartLeg 2",'LineStyle','--')
% line(Leg3Start(1,:),Leg3Start(2,:),Leg3Start(3,:), 'DisplayName', "StartLeg 3",'LineStyle','--')
% line(Leg4Start(1,:),Leg4Start(2,:),Leg4Start(3,:), 'DisplayName', "StartLeg 4",'LineStyle','--')
% 
% line([0 Leg1Start(1,1)],[0 Leg1Start(2,1)],[0 Leg1Start(3,1)], 'DisplayName', "null",'LineStyle','--')
% line([0 Leg2Start(1,1)],[0 Leg2Start(2,1)],[0 Leg2Start(3,1)], 'DisplayName', "null",'LineStyle','--')
% line([0 Leg3Start(1,1)],[0 Leg3Start(2,1)],[0 Leg3Start(3,1)], 'DisplayName', "null",'LineStyle','--')
% line([0 Leg4Start(1,1)],[0 Leg4Start(2,1)],[0 Leg4Start(3,1)], 'DisplayName',"null",'LineStyle','--')


[Leg1End,Leg2End,Leg3End,Leg4End, angles] = Leg4IKAngle(Pnewx,Pnewy,Pnewz,FixedNewRot,L1,L2,offset);

% line(Leg1End(1,:)+Bodyxyz(1),Leg1End(2,:)+Bodyxyz(2),Leg1End(3,:)+Bodyxyz(3), 'DisplayName', "EndLeg 1")
% line(Leg2End(1,:)+Bodyxyz(1),Leg2End(2,:)+Bodyxyz(2),Leg2End(3,:)+Bodyxyz(3), 'DisplayName', "EndLeg 2")
% line(Leg3End(1,:)+Bodyxyz(1),Leg3End(2,:)+Bodyxyz(2),Leg3End(3,:)+Bodyxyz(3), 'DisplayName', "EndLeg 3")
% line(Leg4End(1,:)+Bodyxyz(1),Leg4End(2,:)+Bodyxyz(2),Leg4End(3,:)+Bodyxyz(3), 'DisplayName', "EndLeg 4")
% 
% line([Bodyxyz(1) Leg1End(1,1)+Bodyxyz(1)],[Bodyxyz(2) Leg1End(2,1)+Bodyxyz(2)],[Bodyxyz(3) Leg1End(3,1)+Bodyxyz(3)], 'DisplayName', "null")
% line([Bodyxyz(1) Leg2End(1,1)+Bodyxyz(1)],[Bodyxyz(2) Leg2End(2,1)+Bodyxyz(2)],[Bodyxyz(3) Leg2End(3,1)+Bodyxyz(3)], 'DisplayName', "null")
% line([Bodyxyz(1) Leg3End(1,1)+Bodyxyz(1)],[Bodyxyz(2) Leg3End(2,1)+Bodyxyz(2)],[Bodyxyz(3) Leg3End(3,1)+Bodyxyz(3)], 'DisplayName', "null")
% line([Bodyxyz(1) Leg4End(1,1)+Bodyxyz(1)],[Bodyxyz(2) Leg4End(2,1)+Bodyxyz(2)],[Bodyxyz(3) Leg4End(3,1)+Bodyxyz(3)], 'DisplayName',"null")
% legend()

endpoints = [Leg1End(1,3) Leg2End(1,3) Leg3End(1,3) Leg4End(1,3);
            Leg1End(2,3) Leg2End(2,3) Leg3End(2,3) Leg4End(2,3);
            Leg1End(3,3) Leg2End(3,3) Leg3End(3,3) Leg4End(3,3);
            1 1 1 1]

error = endpoints - Pnew

end

