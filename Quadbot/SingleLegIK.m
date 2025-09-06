%%Using the Elbow Up config

x = 0
y = 0.1
z = -0.6

D = sqrt((x^2) + (y^2))%Determine the magnitude based on xy coordinate
T1 = atan2(y,x)%Determine the first angle 
L1 = upper_leg_length
L2 = lower_leg_length
Maxdist = L1 + L2%Determine the max distance that the leg can reach


if sqrt(D^2+z^2) > Maxdist%If Hypot > Maxdist, then we want to reach the max point on a vector that is closest to given coord.
        direction = [D z] / norm([D z]);%Finds direction vector in format of mag(xy) z
        D = (Maxdist-0.001)*direction(1);%Determines a new xy magnitude based on the direction vector using the max distance possible (the -0.001 is to ensure a triangle)
        new_z = (Maxdist-0.001)*direction(2);%Same as above but for z
else
    new_z = z
end


%Below is the formula for finding the final angles of T2 and T3 for the
%elbow up configuration
beta = acos( ( (L1^2)+(L2^2)-(D^2)-(new_z^2) )/ (2*L1*L2) )
alpha = acos( ( (D^2) + (new_z^2) + (L1^2) - (L2^2) ) / ((2*L1*sqrt( (D^2) + (new_z^2) ))) )
gamma = atan2(new_z,D)
T2 = gamma + alpha
T3 = beta - pi

%Finally using the angles the final coordinates of the leg can be
%determined
x_coord = [0 L1*cos(T2)*cos(T1) L1*cos(T2)*cos(T1) + L2*cos(T2+T3)*cos(T1)]
y_coord = [0 L1*cos(T2)*sin(T1) L1*cos(T2)*sin(T1) + L2*cos(T2+T3)*sin(T1)]
z_coord = [0 L1*sin(T2) L1*sin(T2) + L2*sin(T2+T3)]

%Gives a visual for the results
line(x_coord,y_coord,z_coord,'DisplayName', "Calculated Leg Position");
line([0 x],[0 y],[0 z], 'LineStyle','--','DisplayName', "Given XYZ coordinate");
legend();
view(3)

thetalist = [T1 T2 T3]