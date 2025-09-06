%LEG4IK Summary of this function goes here
%   Detailed explanation goes here


%I have predefined the following Zero location 
%PStartx = [0 torso_length+L1 0 -torso_length-L1]
%PStarty = [torso_length+L1 0 -torso_length-L1 0]
%PStartz = [-L2 -L2 -L2 -L2]



function [TransM1Points,TransM2Points,TransM3Points,TransM4Points, Legs] = Leg4IKAngle(fix_x,fix_y,fix_z, angle, L1, L2, offset)
    
    rotZ = [1/sqrt(2) -1/sqrt(2) 0 0;
            1/sqrt(2) 1/sqrt(2) 0 0;
            0 0 1 0;
            0 0 0 1];

    
    transM1 = rotZ * angle * [0 -1 0 0;
                     1 0 0 offset;
                     0 0 1 0;
                     0 0 0 1];


    %Must have the option to modify the angle of the transformation from
    %Fixed to the leg

    % preprocess = [cos(angle(1,1)) sin(angle(1,1)) cos(angle(1,2)) sin(angle(1,2)) cos(angle(1,3)) sin(angle(1,3));
    %              cos(angle(2,1)) sin(angle(2,1)) cos(angle(2,2)) sin(angle(2,2)) cos(angle(2,3)) sin(angle(2,3));
    %              cos(angle(3,1)) sin(angle(3,1)) cos(angle(3,2)) sin(angle(3,2)) cos(angle(3,3)) sin(angle(3,3));
    %              cos(angle(4,1)) sin(angle(4,1)) cos(angle(4,2)) sin(angle(4,2)) cos(angle(4,3)) sin(angle(4,3))]
    % 
    % transM1 = [1 0 0 0;0 preprocess(1,1) -preprocess(1,2) 0;0 preprocess(1,2) preprocess(1,1) 0;0 0 0 1] * transM1 %Rot in X
    % transM1 = [preprocess(1,3) 0 preprocess(1,4) 0;0 1 0 0;-preprocess(1,4) 0 preprocess(1,3) 0;0 0 0 1] * transM1 %Rot in Y
    % transM1 = [preprocess(1,5) -preprocess(1,6) 0 0;preprocess(1,6) preprocess(1,5) 0 0;0 0 1 0;0 0 0 1] * transM1 %Rot in Z
    
    
    transM2 = rotZ * angle * [1 0 0 offset;
                     0 1 0 0;
                     0 0 1 0;
                     0 0 0 1];
    
    % transM2 = [1 0 0 0;0 preprocess(2,1) -preprocess(2,2) 0;0 preprocess(2,2) preprocess(2,1) 0;0 0 0 1] * transM2 %Rot in X
    % transM2 = [preprocess(2,3) 0 preprocess(2,4) 0;0 1 0 0;-preprocess(2,4) 0 preprocess(2,3) 0;0 0 0 1] * transM2 %Rot in Y
    % transM2 = [preprocess(2,5) -preprocess(2,6) 0 0;preprocess(2,6) preprocess(2,5) 0 0;0 0 1 0;0 0 0 1] * transM2 %Rot in Z


    transM3 = rotZ * angle * [0 1 0 0;
                     -1 0 0 -offset;
                     0 0 1 0;
                     0 0 0 1];

    % transM3 = [1 0 0 0;0 preprocess(3,1) -preprocess(3,2) 0;0 preprocess(3,2) preprocess(3,1) 0;0 0 0 1] * transM3 %Rot in X
    % transM3 = [preprocess(3,3) 0 preprocess(3,4) 0;0 1 0 0;-preprocess(3,4) 0 preprocess(3,3) 0;0 0 0 1] * transM3 %Rot in Y
    % transM3 = [preprocess(3,5) -preprocess(3,6) 0 0;preprocess(3,6) preprocess(3,5) 0 0;0 0 1 0;0 0 0 1] * transM3 %Rot in Z
    % 
    transM4 = rotZ * angle * [-1 0 0 -offset;
                     0 -1 0 0;
                     0 0 1 0;
                     0 0 0 1];
    
    % 
    % transM4 = [1 0 0 0;0 preprocess(4,1) -preprocess(4,2) 0;0 preprocess(4,2) preprocess(4,1) 0;0 0 0 1] * transM4 %Rot in X
    % transM4 = [preprocess(4,3) 0 preprocess(4,4) 0;0 1 0 0;-preprocess(4,4) 0 preprocess(4,3) 0;0 0 0 1] * transM4 %Rot in Y
    % transM4 = [preprocess(4,5) -preprocess(4,6) 0 0;preprocess(4,6) preprocess(4,5) 0 0;0 0 1 0;0 0 0 1] * transM4 %Rot in Z
    % 
    xyzshift = [fix_x;fix_y;fix_z;1 1 1 1];
    xyzshifted =[transM1^-1 * xyzshift(:,1) transM2^-1 * xyzshift(:,2) transM3^-1 * xyzshift(:,3) transM4^-1 * xyzshift(:,4)];
    
    body_x = xyzshifted(1,:);
    body_y = xyzshifted(2,:);
    body_z = xyzshifted(3,:);
    
    
    
    
    D = [sqrt((body_x(1)^2) + (body_y(1)^2)) sqrt((body_x(2)^2) + (body_y(2)^2)) sqrt((body_x(3)^2) + (body_y(3)^2)) sqrt((body_x(4)^2) + (body_y(4)^2))];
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
    
    L1_pw2 = L1^2;
    L2_pw2 = L2^2;
    L1L2_2 = 2*L1*L2;
    
    for i = 1:4
        beta = acos( ( (L1_pw2)+(L2_pw2)-(D(i)^2)-(new_z(i)^2) )/ (L1L2_2) );
        alpha = acos( ( (D(i)^2) + (new_z(i)^2) + (L1_pw2) - (L2_pw2) ) / ((2*L1*sqrt( (D(i)^2) + (new_z(i)^2) ))) );
        gamma = atan2(new_z(i),D(i));
    
        T1 = atan2(body_y(i),body_x(i));
    
        if(T1 > pi/2)
            T1 = pi/2;
        elseif (T1 < -pi/2)
            T1 = -pi/2;
        end
        T2 = gamma + alpha;
        T3 = beta - pi;
        if(T2 > pi/2)
            T2 = pi/2;
        elseif (T2 < -pi/2)
            T2 = -pi/2;
        end
    
        if(T3 > pi/2)
            T3 = pi/2;
        elseif (T3 < -pi/2)
            T3 = -pi/2;
        end
        T1 = T1*-1;
        Legs(i,:) = [T3 T2 T1];
    end
    x_coord = [0 0 0;0 0 0;0 0 0;0 0 0];
    y_coord = [0 0 0;0 0 0;0 0 0;0 0 0];
    z_coord = [0 0 0;0 0 0;0 0 0;0 0 0];
    
    
    for i = 1:4
        x_coord(i,:) = [0 L1*cos(Legs(i,2))*cos(-Legs(i,3)) L1*cos(Legs(i,2))*cos(-Legs(i,3)) + L2*cos(Legs(i,2)+Legs(i,1))*cos(-Legs(i,3))];
        y_coord(i,:) = [0 L1*cos(Legs(i,2))*sin(-Legs(i,3)) L1*cos(Legs(i,2))*sin(-Legs(i,3)) + L2*cos(Legs(i,2)+Legs(i,1))*sin(-Legs(i,3))];
        z_coord(i,:) = [0 L1*sin(Legs(i,2)) L1*sin(Legs(i,2)) + L2*sin(Legs(i,2)+Legs(i,1))];
    end
    TransM1Points = transM1 * [x_coord(1,:); y_coord(1,:); z_coord(1,:);1 1 1];
    
    TransM2Points = transM2 * [x_coord(2,:); y_coord(2,:); z_coord(2,:);1 1 1];
    
    TransM3Points = transM3 * [x_coord(3,:); y_coord(3,:); z_coord(3,:);1 1 1];
    
    TransM4Points = transM4 * [x_coord(4,:); y_coord(4,:); z_coord(4,:);1 1 1];

    errorLeg1 = [fix_x(1); fix_y(1); fix_z(1); 1] - TransM1Points(:,3);
    errorLeg2 = [fix_x(2); fix_y(2); fix_z(2); 1] - TransM2Points(:,3);
    errorLeg3 = [fix_x(3); fix_y(3); fix_z(3); 1] - TransM3Points(:,3);
    errorLeg4 = [fix_x(4); fix_y(4); fix_z(4); 1] - TransM4Points(:,3);


end

