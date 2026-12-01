function finalerr = urRRcontrol(gdesired, K, ur, type)
    Tstep = 0.1;
    tol_v = 0.05;
    tol_w = deg2rad(15);
    tol_sing = 0.01;
    max_iter = 500;
    finalerr = -1;
    for k = 1:max_iter
        q = ur.get_current_joints();
        q = q(:);
        gst = urFwdKin(q, type);
        J = urBodyJacobian(q, type);
        % Singularity check
        if manipulability(J, 'sigmamin') < tol_sing
            return;
        end

        % Error twist
        xi = getXi(FINV(gdesired)*gst);

        % Convergence check
        if norm(xi(1:3)) < tol_v && ...
           norm(xi(4:6)) < tol_w

            finalerr = 100*norm(gdesired(1:3,4) ...
                              - gst(1:3,4));
            return;
        end

        % Resolved-rate control
        qnext = q - K*Tstep*(J\xi);

        ur.move_joints(qnext, Tstep);
        pause(Tstep);

    end

end
