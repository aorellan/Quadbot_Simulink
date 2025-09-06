%%Using the Elbow Up config
%Implementation of the IK for four legs using the same math as in the single leg IK
%Given an xyz coordinate matrix, the leg length, and the distance from centre point to the first joint calcs the legs angles
%XYZ coordinates are formated as x = [a b c d] y = [e f g h] z = [i j k l] where leg 1 has xyz coordinate {a e i} leg 2 has {b f i}, etc

%Assumes the following Leg orientation
%              L1
%  
%
%     L4       {S}        L2
%
%
%              L3
%Additionally all legs have the following hold true when looking above 
%               X
%               ^
%               |
%        Y<--- {LX}
%That is to say that -pi/2 will reach Y the axis and +pi/2 will reach -Y axis and 0 will reach the X axis
%
%







function [TransM1Points,TransM2Points,TransM3Points,TransM4Points, Legs] = MLegIK(fix_x,fix_y,fix_z, L1, L2, offset)

    
    transM1 = [0 -1 0 0;
               1 0 0 offset;
               0 0 1 0;
               0 0 0 1]%Transformation matrix from the centre {S} to the first leg
    
    transM2 = [1 0 0 offset;
               0 1 0 0;
               0 0 1 0;
               0 0 0 1]
    
    transM3 = [0 1 0 0;
               -1 0 0 -offset;
               0 0 1 0;
               0 0 0 1]
    
    transM4 = [-1 0 0 -offset;
               0 -1 0 0;
               0 0 1 0;
               0 0 0 1]
    
    
    
    xyzshift = [fix_x;fix_y;fix_z;1 1 1 1]
    
    
    xyzshifted =[transM1^-1 * xyzshift(:,1) transM2^-1 * xyzshift(:,2) transM3^-1 * xyzshift(:,3) transM4^-1 * xyzshift(:,4)]
    %xyzshifted are the points in the Legs coordinate system, this is done by multiplying by the inverse of the transformation matrix
    %We have point as P_ac and want P_bc so we use the transformation matrix T_ab and do T_ab^-1 = T_ba, P_bc = T_ba * P_ac 


    body_x = xyzshifted(1,:)
    body_y = xyzshifted(2,:)
    body_z = xyzshifted(3,:)
    
    
    
    
    D = [sqrt((body_x(1)^2) + (body_y(1)^2)) sqrt((body_x(2)^2) + (body_y(2)^2)) sqrt((body_x(3)^2) + (body_y(3)^2)) sqrt((body_x(4)^2) + (body_y(4)^2))]
    Leg1 = [0 0 0];
    Leg2 = [0 0 0];
    Leg3 = [0 0 0];
    Leg4 = [0 0 0];
    Legs = [Leg1;Leg2;Leg3;Leg4];
    
    
    
    Maxdist = L1 + L2;
    new_z = [0 0 0 0];
    
    
    for i = 1:4
        if sqrt(D(i)^2+body_z(i)^2) > Maxdist
            direction = [D(i) body_z(i)] / norm([D(i) body_z(i)]);
            
            
            D(i) = (Maxdist-0.001)*direction(1);
            new_z(i) = (Maxdist-0.001)*direction(2);
        else
            new_z(i) = body_z(i);
        end
    end
    %Preprocessing
    L1_pw2 = L1^2;
    L2_pw2 = L2^2;
    L1L2_2 = 2*L1*L2;
    
    %Same IK math as SingleLegIK with some additional preprocessing improvements
    for i = 1:4
        beta = acos( ( (L1_pw2)+(L2_pw2)-(D(i)^2)-(new_z(i)^2) )/ (L1L2_2) )
        alpha = acos( ( (D(i)^2) + (new_z(i)^2) + (L1_pw2) - (L2_pw2) ) / ((2*L1*sqrt( (D(i)^2) + (new_z(i)^2) ))) )
        gamma = atan2(new_z(i),D(i))
    
        T1 = atan2(body_y(i),body_x(i))
    
        if(T1 > pi/2)
            T1 = pi/2
        elseif (T1 < -pi/2)
            T1 = -pi/2
        end
        T2 = gamma + alpha
        T3 = beta - pi
        %Following is to ensure the angle is an acceptable value
        if(T2 > pi/2)
            T2 = pi/2
        elseif (T2 < -pi/2)
            T2 = -pi/2
        end
    
        if(T3 > pi/2)
            T3 = pi/2
        elseif (T3 < -pi/2)
            T3 = -pi/2
        end
       
        Legs(i,:) = [T1 T2 T3 ]
    end

    x_coord = [0 0 0;0 0 0;0 0 0;0 0 0]
    y_coord = [0 0 0;0 0 0;0 0 0;0 0 0]
    z_coord = [0 0 0;0 0 0;0 0 0;0 0 0]
    
    
    for i = 1:4
        x_coord(i,:) = [0 L1*cos(Legs(i,2))*cos(Legs(i,1)) L1*cos(Legs(i,2))*cos(Legs(i,1)) + L2*cos(Legs(i,2)+Legs(i,3))*cos(Legs(i,1))]
        y_coord(i,:) = [0 L1*cos(Legs(i,2))*sin(Legs(i,1)) L1*cos(Legs(i,2))*sin(Legs(i,1)) + L2*cos(Legs(i,2)+Legs(i,3))*sin(Legs(i,1))]
        z_coord(i,:) = [0 L1*sin(Legs(i,2)) L1*sin(Legs(i,2)) + L2*sin(Legs(i,2)+Legs(i,3))]
    end
    TransM1Points = transM1 * [x_coord(1,:); y_coord(1,:); z_coord(1,:);1 1 1]
    
    TransM2Points = transM2 * [x_coord(2,:); y_coord(2,:); z_coord(2,:);1 1 1]
    
    TransM3Points = transM3 * [x_coord(3,:); y_coord(3,:); z_coord(3,:);1 1 1]
    
    TransM4Points = transM4 * [x_coord(4,:); y_coord(4,:); z_coord(4,:);1 1 1]

end

L1 = upper_leg_length;
L2 = lower_leg_length;
offset = torso_length;

%Test values should result in the legs being positioned like 
%   *********
%           *
%           *
%           *
%
%fix_x = [0 offset+L1 0 -offset-L1]
%fix_y = [offset+L1 0 -offset-L1 0]
%fix_z = [-L2 -L2 -L2 -L2]
%

%Additional test for offsets in xyz
x_offset = 0.2;
y_offset = 0;
z_offset = 0.01;
fix_x = [0+x_offset offset+L1+x_offset 0+x_offset -offset-L1+x_offset];
fix_y = [offset+L1+y_offset 0+y_offset -offset-L1+y_offset 0+y_offset];
fix_z = [-L2+z_offset -L2+z_offset -L2+z_offset -L2+z_offset];


[TransM1Points,TransM2Points,TransM3Points,TransM4Points, Legs] = MLegIK(fix_x,fix_y,fix_z, L1, L2, offset)

line(TransM1Points(1,:),TransM1Points(2,:),TransM1Points(3,:), 'DisplayName', "Leg 1")
line(TransM2Points(1,:),TransM2Points(2,:),TransM2Points(3,:), 'DisplayName', "Leg 2")
line(TransM3Points(1,:),TransM3Points(2,:),TransM3Points(3,:), 'DisplayName', "Leg 3")
line(TransM4Points(1,:),TransM4Points(2,:),TransM4Points(3,:), 'DisplayName', "Leg 4")

line([0 TransM1Points(1,1)],[0 TransM1Points(2,1)],[0 TransM1Points(3,1)])
line([0 TransM2Points(1,1)],[0 TransM2Points(2,1)],[0 TransM2Points(3,1)])
line([0 TransM3Points(1,1)],[0 TransM3Points(2,1)],[0 TransM3Points(3,1)])
line([0 TransM4Points(1,1)],[0 TransM4Points(2,1)],[0 TransM4Points(3,1)])

line([0 fix_x(1)],[0 fix_y(1)],[0 fix_z(1)], 'DisplayName', "Given XYZ coordinate(L1)", 'LineStyle','--')
line([0 fix_x(2)],[0 fix_y(2)],[0 fix_z(2)], 'DisplayName', "Given XYZ coordinate(L2)", 'LineStyle','--')
line([0 fix_x(3)],[0 fix_y(3)],[0 fix_z(3)], 'DisplayName', "Given XYZ coordinate(L3)", 'LineStyle','--')
line([0 fix_x(4)],[0 fix_y(4)],[0 fix_z(4)], 'DisplayName',"Given XYZ coordinate(L4)", 'LineStyle','--')
view(3)
legend()

%This code is used in the quadbottest2.slx for moving the joints, at startup should give the same results as in the matlab graph produced above
jAngsL1 = [0 Legs(1,3) Legs(1,2) Legs(1,1)]
jAngsL2 = [0 Legs(2,3) Legs(2,2) Legs(2,1)]
jAngsL3 = [0 Legs(3,3) Legs(3,2) Legs(3,1)]
jAngsL4 = [0 Legs(4,3) Legs(4,2) Legs(4,1)]