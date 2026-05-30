clc;
clear;
close all;

model = CreateModel();
CostFunction = @(x) MyCost(x, model);
waypoints = model.n;
waypointSize = [1 waypoints];
angleRange = pi/4;
posMax.r = 2 * norm(model.start - model.end) / waypoints;
posMin.r = 0;
posMin.psi = -angleRange;
posMax.psi = angleRange;
dirVec = model.end - model.start;
initAngle = atan2(dirVec(2), dirVec(1));
posMin.phi = initAngle - angleRange;
posMax.phi = initAngle + angleRange;
velScale = 0.5;
velMax.r = velScale * (posMax.r - posMin.r);
velMin.r = -velMax.r;
velMax.psi = velScale * (posMax.psi - posMin.psi);
velMin.psi = -velMax.psi;
velMax.phi = velScale * (posMax.phi - posMin.phi);
velMin.phi = -velMax.phi;
maxIter = 200;
swarmSize = 500;
inertia = 1;
inertiaDamp = 0.98;
cogWeight = 1.5;
socWeight = 1.5;
emptyParticle.Position = [];
emptyParticle.Velocity = [];
emptyParticle.Cost = [];
emptyParticle.Best.Position = [];
emptyParticle.Best.Cost = [];
globalBest.Cost = inf;
particles = repmat(emptyParticle, swarmSize, 1);
initialized = false;
while ~initialized
    disp("Initialising...");
    for i = 1:swarmSize
        particles(i).Position = CreateRandomSolution(waypointSize, posMin, posMax);
        particles(i).Velocity.r = zeros(waypointSize);
        particles(i).Velocity.psi = zeros(waypointSize);
        particles(i).Velocity.phi = zeros(waypointSize);
        particles(i).Cost = CostFunction(particles(i).Position);
        particles(i).Best.Position = particles(i).Position;
        particles(i).Best.Cost = particles(i).Cost;
        if particles(i).Best.Cost < globalBest.Cost
            globalBest = particles(i).Best;
            initialized = true;
        end
    end
end

bestCost = zeros(maxIter, 1);

for it = 1:maxIter
    bestCost(it) = globalBest.Cost;

    for i = 1:swarmSize
        particles(i).Velocity.r = inertia * particles(i).Velocity.r ...
            + cogWeight * rand(waypointSize) .* (particles(i).Best.Position.r - particles(i).Position.r) ...
            + socWeight * rand(waypointSize) .* (globalBest.Position.r - particles(i).Position.r);
        particles(i).Velocity.r = max(particles(i).Velocity.r, velMin.r);
        particles(i).Velocity.r = min(particles(i).Velocity.r, velMax.r);
        particles(i).Position.r = particles(i).Position.r + particles(i).Velocity.r;
        outOfRange = (particles(i).Position.r < posMin.r | particles(i).Position.r > posMax.r);
        particles(i).Velocity.r(outOfRange) = -particles(i).Velocity.r(outOfRange);
        particles(i).Position.r = max(particles(i).Position.r, posMin.r);
        particles(i).Position.r = min(particles(i).Position.r, posMax.r);

        particles(i).Velocity.psi = inertia * particles(i).Velocity.psi ...
            + cogWeight * rand(waypointSize) .* (particles(i).Best.Position.psi - particles(i).Position.psi) ...
            + socWeight * rand(waypointSize) .* (globalBest.Position.psi - particles(i).Position.psi);
        particles(i).Velocity.psi = max(particles(i).Velocity.psi, velMin.psi);
        particles(i).Velocity.psi = min(particles(i).Velocity.psi, velMax.psi);
        particles(i).Position.psi = particles(i).Position.psi + particles(i).Velocity.psi;
        outOfRange = (particles(i).Position.psi < posMin.psi | particles(i).Position.psi > posMax.psi);
        particles(i).Velocity.psi(outOfRange) = -particles(i).Velocity.psi(outOfRange);
        particles(i).Position.psi = max(particles(i).Position.psi, posMin.psi);
        particles(i).Position.psi = min(particles(i).Position.psi, posMax.psi);

        particles(i).Velocity.phi = inertia * particles(i).Velocity.phi ...
            + cogWeight * rand(waypointSize) .* (particles(i).Best.Position.phi - particles(i).Position.phi) ...
            + socWeight * rand(waypointSize) .* (globalBest.Position.phi - particles(i).Position.phi);
        particles(i).Velocity.phi = max(particles(i).Velocity.phi, velMin.phi);
        particles(i).Velocity.phi = min(particles(i).Velocity.phi, velMax.phi);
        particles(i).Position.phi = particles(i).Position.phi + particles(i).Velocity.phi;
        outOfRange = (particles(i).Position.phi < posMin.phi | particles(i).Position.phi > posMax.phi);
        particles(i).Velocity.phi(outOfRange) = -particles(i).Velocity.phi(outOfRange);
        particles(i).Position.phi = max(particles(i).Position.phi, posMin.phi);
        particles(i).Position.phi = min(particles(i).Position.phi, posMax.phi);

        particles(i).Cost = CostFunction(particles(i).Position);

        if particles(i).Cost < particles(i).Best.Cost
            particles(i).Best.Position = particles(i).Position;
            particles(i).Best.Cost = particles(i).Cost;
            if particles(i).Best.Cost < globalBest.Cost
                globalBest = particles(i).Best;
            end
        end
    end

    inertia = inertia * inertiaDamp;
    disp(['Iteration ' num2str(it) ': Best Cost = ' num2str(bestCost(it))]);
end

bestPath = SphericalToCart(globalBest.Position, model);
disp("Best solution...");
bestPath
smoothFactor = 0.95;
PlotSolution(bestPath, model, smoothFactor);
figure;
plot(bestCost, 'LineWidth', 2);
xlabel('Iteration');
ylabel('Best Cost');
grid on;
