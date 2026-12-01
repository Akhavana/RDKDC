function mu = manipulability(J, measure)
    s = svd(J);
    switch measure
        case 'sigmamin'
            mu = min(s);
        case 'detjac'
            mu = abs(det(J));
        case 'invcond'
            mu = min(s)/max(s);
        otherwise
            error('Invalid manipulability measure.');
    end
end
