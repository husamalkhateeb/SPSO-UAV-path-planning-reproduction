function cartPath = SphericalToCart(sol, model)

  startX = model.start(1);
  startY = model.start(2);
  startZ = model.start(3);
  waypoints = model.n;

  radDist = sol.r;
  azimuth = sol.phi;
  elev = sol.psi;

  xCoord(1) = startX + radDist(1) * cos(elev(1)) * sin(azimuth(1));
  if xCoord(1) > model.xmax, xCoord(1) = model.xmax; end
  if xCoord(1) < model.xmin, xCoord(1) = model.xmin; end

  yCoord(1) = startY + radDist(1) * cos(elev(1)) * cos(azimuth(1));
  if yCoord(1) > model.ymax, yCoord(1) = model.ymax; end
  if yCoord(1) < model.ymin, yCoord(1) = model.ymin; end

  zCoord(1) = startZ + radDist(1) * sin(elev(1));
  if zCoord(1) > model.zmax, zCoord(1) = model.zmax; end
  if zCoord(1) < model.zmin, zCoord(1) = model.zmin; end

  for i = 2:waypoints
      xCoord(i) = xCoord(i-1) + radDist(i) * cos(elev(i)) * sin(azimuth(i));
      if xCoord(i) > model.xmax, xCoord(i) = model.xmax; end
      if xCoord(i) < model.xmin, xCoord(i) = model.xmin; end

      yCoord(i) = yCoord(i-1) + radDist(i) * cos(elev(i)) * cos(azimuth(i));
      if yCoord(i) > model.ymax, yCoord(i) = model.ymax; end
      if yCoord(i) < model.ymin, yCoord(i) = model.ymin; end

      zCoord(i) = zCoord(i-1) + radDist(i) * sin(elev(i));
      if zCoord(i) > model.zmax, zCoord(i) = model.zmax; end
      if zCoord(i) < model.zmin, zCoord(i) = model.zmin; end
  end

  cartPath.x = xCoord;
  cartPath.y = yCoord;
  cartPath.z = zCoord;

end
