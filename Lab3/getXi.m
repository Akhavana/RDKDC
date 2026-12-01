function xi = getXi(g)
    R = g(1:3,1:3);
    p = g(1:3,4);
    axang = rotm2axang(R);
    theta = axang(4);
    w = theta*axang(1:3)';
    W = [0     -w(3)  w(2);
         w(3)   0    -w(1);
        -w(2)   w(1)  0];

    if theta < 1e-4
        A = eye(3) + W/2 + W^2/6;
    else
        A = eye(3) ...
            + (1-cos(theta))/theta^2*W ...
            + (theta-sin(theta))/theta^3*W^2;
    end
    v = A\p;
    xi = [v; w];
end
