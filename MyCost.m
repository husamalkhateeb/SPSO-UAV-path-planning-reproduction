function cost = MyCost(sol, model)
    infCost = inf;
    waypoints = model.n;
    terHeight = model.H;
    points = SphericalToCart(sol, model);
    xCoord = points.x;
    yCoord = points.y;
    zCoord = points.z;
    startX = model.start(1);
    startY = model.start(2);
    startZ = model.start(3);
    endX = model.end(1);
    endY = model.end(2);
    endZ = model.end(3);
    fullX = [startX, xCoord, endX];
    fullY = [startY, yCoord, endY];
    fullZ = [startZ, zCoord, endZ];
    totalPts = size(fullX, 2);
    absAlt = zeros(1, totalPts);
    obstacles = model.threats;
    numObs = size(obstacles, 1);
    uavSize = 1;
    safetyDist = 10 * uavSize;
    maxTurn = 45;
    maxClimb = 45;

    for i = 1:totalPts
        absAlt(i) = fullZ(i) + terHeight(round(fullY(i)), round(fullX(i)));
    end

    lengthCost = 0;
    for i = 1:totalPts-1
        step = [fullX(i+1) - fullX(i); fullY(i+1) - fullY(i); absAlt(i+1) - absAlt(i)];
        lengthCost = lengthCost + norm(step);
    end

    threatCost = 0;
    for i = 1:numObs
        obsX = obstacles(i, 1);
        obsY = obstacles(i, 2);
        obsRadius = obstacles(i, 4);
        for j = 1:totalPts-1
            clearance = DistP2S([obsX obsY], [fullX(j) fullY(j)], [fullX(j+1) fullY(j+1)]);
            if clearance > (obsRadius + uavSize + safetyDist)
                obsCost = 0;
            elseif clearance < (obsRadius + uavSize)
                obsCost = infCost;
            else
                obsCost = (obsRadius + uavSize + safetyDist) - clearance;
            end
            threatCost = threatCost + obsCost;
        end
    end

    altCost = 0;
    for i = 1:waypoints
       if zCoord(i) < 0
           altNode = infCost;
       else
           altNode = abs(zCoord(i) - (model.zmax + model.zmin) / 2);
       end
       altCost = altCost + altNode;
    end

    smoothCost = 0;
    for i = 1:totalPts-2
        for j = i:-1:1
            seg1 = [fullX(j+1) - fullX(j); fullY(j+1) - fullY(j); 0];
            if nnz(seg1) ~= 0
                break;
            end
        end
        for j = i:totalPts-2
            seg2 = [fullX(j+2) - fullX(j+1); fullY(j+2) - fullY(j+1); 0];
            if nnz(seg2) ~= 0
                break;
            end
        end
        climb1 = atan2d(absAlt(i+1) - absAlt(i), norm(seg1));
        climb2 = atan2d(absAlt(i+2) - absAlt(i+1), norm(seg2));
        turnAngle = atan2d(norm(cross(seg1, seg2)), dot(seg1, seg2));
        if abs(turnAngle) > maxTurn
            smoothCost = smoothCost + abs(turnAngle);
        end
        if abs(climb2 - climb1) > maxClimb
            smoothCost = smoothCost + abs(climb2 - climb1);
        end
    end

    w1 = 5;
    w2 = 1;
    w3 = 10;
    w4 = 1;
    cost = w1*lengthCost + w2*threatCost + w3*altCost + w4*smoothCost;
end
