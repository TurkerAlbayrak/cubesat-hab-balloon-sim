% =========================================================================
% ADVANCED HIGH-ALTITUDE BALLOON (HAB) + CUBESAT 6-DOF PHYSICS SIMULATOR
% =========================================================================
%
% TEK DOSYA / TEK TIKLA CALISTIRMA
%
% Bu surum:
%   1) Standart atmosfer: T, P, rho, sound speed, viscosity
%   2) Ideal helium expansion
%   3) Balloon burst by diameter
%   4) Altitude-dependent gravity
%   5) Earth rotation / Coriolis acceleration
%   6) 3-D altitude-dependent wind + smooth gusts
%   7) Relative air velocity
%   8) Balloon aerodynamic drag
%   9) Smooth parachute deployment (shock-free Cd/area ramp)
%  10) Parachute drag
%  11) Full 6-DOF translation + rotation
%  12) Quaternion attitude propagation
%  13) Full inertia tensor (off-diagonal terms)
%  14) Aerodynamic CubeSat force + CP torque
%  15) Parachute/tether attachment torque approximation
%  16) Gravity-gradient torque
%  17) Altitude-dependent atmospheric attitude damping
%  18) Sensor-ready TRUE state outputs
%  19) Detailed plots + summary + balloon table
%
% IMPORTANT:
%   Bu dosya MATLAB temel fonksiyonlariyla calisacak sekilde yazilmistir.
%   Aerospace Toolbox gerektirmez.
%
% STATE:
%   X = [rx ry rz vx vy vz qw qx qy qz wx wy wz]'
%
% WORLD FRAME:
%   x = East
%   y = North
%   z = Up
%
% BODY FRAME:
%   x,y,z = CubeSat body axes
%
% Quaternion:
%   q = body -> world
%
% =========================================================================

clear;
clc;
close all;

fprintf('\n');
fprintf('============================================================\n');
fprintf('        ADVANCED HAB + CUBESAT 6-DOF PHYSICS SIMULATOR\n');
fprintf('============================================================\n');
fprintf('Simulation starting...\n\n');

%% ========================================================================
% 1) MODEL PARAMETERS
% ========================================================================

p = struct();

% ---------------- Earth ----------------
p.Re              = 6371000;             % m
p.mu               = 3.986004418e14;     % m^3/s^2
p.omegaEarth       = 7.2921159e-5;       % rad/s
p.latitude         = deg2rad(39.0);      % generic launch latitude

% ---------------- Gravity ----------------
p.g0               = 9.80665;            % m/s^2

% ---------------- Balloon / helium ----------------
p.R_he             = 2077.0;             % J/(kg K)
p.initialDiameter  = 2.04;               % m
p.burstDiameter    = 8.00;               % m

p.Cd_balloon       = 0.30;
p.balloon_mass     = 1.50;               % kg

% Payload + flight train
p.payload_mass     = 1.20;               % kg
p.flightTrainMass  = 0.20;               % kg
p.parachute_mass   = 0.08;               % kg

% Helium mass is calculated from the desired initial diameter.
[T0,P0,rho0,~,mu0] = atmosphereModel(0,p);

V0 = (pi/6)*p.initialDiameter^3;
p.m_he = P0*V0/(p.R_he*T0);

p.m_ascent  = p.payload_mass + p.flightTrainMass + ...
             p.parachute_mass + p.balloon_mass + p.m_he;

p.m_descent = p.payload_mass + p.flightTrainMass + p.parachute_mass;

% ---------------- Parachute ----------------
p.chuteDiameter       = 1.20;             % m
p.A_chute              = pi*(p.chuteDiameter/2)^2;
p.Cd_chute_max         = 1.50;

p.chuteDeployDuration  = 3.0;             % s
p.chuteReefFraction    = 0.12;            % first small reefed stage

% ---------------- CubeSat body ----------------
p.bodyDims = [0.10; 0.10; 0.10];           % m
p.Cd_body  = 1.10;

% Full, asymmetric inertia tensor kg m^2.
p.I_body = [ ...
     0.0200  0.0010 -0.0005;
     0.0010  0.0300  0.0008;
    -0.0005  0.0008  0.0400 ];

% Center-of-pressure offset from CG, body coordinates.
p.r_cp_body = [ ...
     0.020;
    -0.015;
     0.010 ];

% Parachute attachment point from payload CG.
p.r_chute_body = [ ...
     0.00;
     0.00;
     0.45 ];

% Small residual disturbance torque, representing imperfections.
p.residualTorque = [ ...
    2.0e-7;
   -1.5e-7;
    1.0e-7 ];

% ---------------- Atmospheric damping ----------------
p.c_damp = 5.0e-5;

% ---------------- Initial attitude ----------------
q0 = [1;0;0;0];

% Initial angular velocity.
w0 = deg2rad([25;18;12]);

% Initial position [East North Up].
r0 = [0;0;0];

% Initial ground velocity.
v0 = [0;0;0];

X0 = [r0; v0; q0; w0];

%% ========================================================================
% 2) CHECK MODEL
% ========================================================================

fprintf('Initial helium mass      : %.4f kg\n',p.m_he);
fprintf('Ascent total mass        : %.4f kg\n',p.m_ascent);
fprintf('Descent total mass       : %.4f kg\n',p.m_descent);
fprintf('Initial balloon volume   : %.3f m^3\n',V0);
fprintf('Initial balloon diameter : %.2f m\n',p.initialDiameter);
fprintf('Burst diameter            : %.2f m\n',p.burstDiameter);

if min(eig(p.I_body)) <= 0
    error('Inertia tensor is not positive definite.');
end

%% ========================================================================
% 3) ASCENT
% ========================================================================

fprintf('\nASCENT SIMULATION STARTED...\n\n');

opts1 = odeset( ...
    'Events', @(t,X) burstEvent(t,X,p), ...
    'RelTol', 1e-7, ...
    'AbsTol', 1e-9, ...
    'MaxStep', 2.0);

tspan1 = [0 3*3600];

[t1,X1,te,~,~] = ode45( ...
    @(t,X) ascentDynamics(t,X,p), ...
    tspan1, ...
    X0, ...
    opts1);

if isempty(te)
    error(['Balloon did not reach the burst diameter within the ', ...
           'simulation window.']);
end

burstTime = t1(end);
burstState = X1(end,:)';

burstAlt = burstState(3);
burstPos = burstState(1:3);
burstVel = burstState(4:6);

p.burstTime = burstTime;

fprintf('BALLOON BURST!\n');
fprintf('Burst altitude : %.2f km\n',burstAlt/1000);
fprintf('Burst time     : %.2f min\n\n',burstTime/60);

%% ========================================================================
% 4) DESCENT
% ========================================================================

fprintf('DESCENT SIMULATION STARTED...\n\n');

opts2 = odeset( ...
    'Events', @groundEvent, ...
    'RelTol', 1e-7, ...
    'AbsTol', 1e-9, ...
    'MaxStep', 1.0);

tspan2 = [burstTime burstTime + 3*3600];

[t2,X2] = ode45( ...
    @(t,X) descentDynamics(t,X,p), ...
    tspan2, ...
    burstState, ...
    opts2);

% Combine without duplicate burst state.
tAll = [t1; t2(2:end)];
XAll = [X1; X2(2:end,:)];

% Normalize quaternions after integration.
for k = 1:size(XAll,1)
    q = XAll(k,7:10);
    nq = norm(q);
    if nq > 1e-12
        XAll(k,7:10) = q/nq;
    else
        XAll(k,7:10) = [1 0 0 0];
    end
end

%% ========================================================================
% 5) POST PROCESSING
% ========================================================================

N = numel(tAll);

altitude = XAll(:,3);
vx = XAll(:,4);
vy = XAll(:,5);
vz = XAll(:,6);

speedGround = sqrt(vx.^2 + vy.^2 + vz.^2);

roll  = zeros(N,1);
pitch = zeros(N,1);
yaw   = zeros(N,1);

wx = XAll(:,11);
wy = XAll(:,12);
wz = XAll(:,13);

wMag = sqrt(wx.^2 + wy.^2 + wz.^2);

rhoArr       = zeros(N,1);
pressureArr  = zeros(N,1);
tempArr      = zeros(N,1);
soundArr     = zeros(N,1);
muArr        = zeros(N,1);

diameterArr  = zeros(N,1);
volumeArr    = zeros(N,1);
windArr      = zeros(N,3);

relVelArr    = zeros(N,3);
relSpeedArr  = zeros(N,1);

qDynArr      = zeros(N,1);
dragBalloon  = zeros(N,1);
dragChute    = zeros(N,1);
dragBody     = zeros(N,1);

buoyancyArr  = zeros(N,1);
gravityArr   = zeros(N,1);
deployment   = zeros(N,1);

tauAero      = zeros(N,3);
tauGG        = zeros(N,3);

for k = 1:N

    z = max(altitude(k),0);

    [T,P,rho,a,mu] = atmosphereModel(z,p);

    rhoArr(k)      = rho;
    pressureArr(k) = P;
    tempArr(k)     = T;
    soundArr(k)    = a;
    muArr(k)       = mu;

    [Vb,db,~,~] = balloonProperties(z,p);

    volumeArr(k)   = Vb;
    diameterArr(k) = db;

    wind = windModel(z,tAll(k),p);
    windArr(k,:) = wind';

    v = XAll(k,4:6)';

    vrel = v - wind;
    relVelArr(k,:) = vrel';
    relSpeedArr(k) = norm(vrel);

    qDynArr(k) = 0.5*rho*norm(vrel)^2;

    if tAll(k) <= burstTime
        dragBalloon(k) = ...
            0.5*rho*p.Cd_balloon*(pi*(db/2)^2)*norm(vrel)^2;

        buoyancyArr(k) = rho*Vb*gravityAtAltitude(z,p);

        dragChute(k) = 0;
        dragBody(k) = 0;

    else
        dep = parachuteDeployment(tAll(k),p);
        deployment(k) = dep;

        CdChute = p.Cd_chute_max*dep;
        Aeff = p.A_chute*dep;

        dragChute(k) = ...
            0.5*rho*CdChute*Aeff*norm(vrel)^2;

        dragBalloon(k) = 0;

        q = XAll(k,7:10)';
        R = quatToRotm(q);

        vb = R'*vrel;

        Fb = bodyAeroForce(vb,rho,p);

        dragBody(k) = norm(Fb);

        tauAero(k,:) = ...
            (cross(p.r_cp_body,Fb))';

        rEarth = ...
            [XAll(k,1); XAll(k,2); p.Re + z];

        tauGG(k,:) = ...
            gravityGradientTorque(q,rEarth,p)';
    end

    gravityArr(k) = gravityAtAltitude(z,p);

    [roll(k),pitch(k),yaw(k)] = ...
        quaternionToEuler(XAll(k,7:10)');

end

%% ========================================================================
% 6) FINAL RESULTS
% ========================================================================

landing = XAll(end,1:2);
landingDistance = norm(landing);

fprintf('============================================================\n');
fprintf('                         RESULTS\n');
fprintf('============================================================\n');

fprintf('Burst altitude        : %.2f km\n',burstAlt/1000);
fprintf('Burst time            : %.2f min\n',burstTime/60);

fprintf('Landing X             : %.1f m\n',XAll(end,1));
fprintf('Landing Y             : %.1f m\n',XAll(end,2));
fprintf('Landing distance      : %.2f km\n',landingDistance/1000);

fprintf('Final altitude        : %.2f m\n',XAll(end,3));
fprintf('Final vertical speed  : %.2f m/s\n',XAll(end,6));
fprintf('Final ground speed    : %.2f m/s\n',speedGround(end));
fprintf('Final angular speed   : %.3f deg/s\n',rad2deg(wMag(end)));

fprintf('Max relative airspeed : %.2f m/s\n',max(relSpeedArr));
fprintf('Max dynamic pressure  : %.2f Pa\n',max(qDynArr));

fprintf('============================================================\n');
fprintf('SIMULATION COMPLETE.\n');
fprintf('============================================================\n');

%% ========================================================================
% 7) BALLOON EXPANSION TABLE
% ========================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf('                    BALLOON EXPANSION\n');
fprintf('============================================================\n');
fprintf('Altitude       Pressure       Temperature       Diameter\n');
fprintf('------------------------------------------------------------\n');

sampleAlt = [0 5000 10000 15000 20000 25000 burstAlt];

for h = sampleAlt

    [T,P,~,~,~] = atmosphereModel(h,p);
    [~,d,~,~] = balloonProperties(h,p);

    fprintf('%8.0f m    %12.0f Pa    %10.2f K       %8.2f m\n', ...
        h,P,T,d);
end

%% ========================================================================
% 8) MAIN FLIGHT FIGURE
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','HAB V3 - Flight Physics', ...
    'Position',[50 50 1500 850]);

% ---------------- 3D trajectory ----------------
subplot(2,3,1);

plot3( ...
    XAll(:,1)/1000, ...
    XAll(:,2)/1000, ...
    altitude/1000, ...
    'LineWidth',1.2);

hold on;

plot3( ...
    burstPos(1)/1000, ...
    burstPos(2)/1000, ...
    burstAlt/1000, ...
    'ro', ...
    'MarkerFaceColor','r');

grid on;
xlabel('East [km]');
ylabel('North [km]');
zlabel('Altitude [km]');
title('3-D HAB trajectory');
legend('Flight path','Burst','Location','best');

% ---------------- Altitude / vertical speed ----------------
subplot(2,3,2);

yyaxis left
plot(tAll/60,altitude/1000,'LineWidth',1.2);
ylabel('Altitude [km]');

yyaxis right
plot(tAll/60,vz,'LineWidth',1.1);
ylabel('Vertical velocity [m/s]');

xlabel('Time [min]');
grid on;
title('Altitude and vertical velocity');

% ---------------- Balloon diameter ----------------
subplot(2,3,3);

plot(altitude/1000,diameterArr,'LineWidth',1.3);
hold on;
yline(p.burstDiameter,'--','Burst diameter');
grid on;

xlabel('Altitude [km]');
ylabel('Balloon diameter [m]');
title('Balloon expansion');

% ---------------- Dynamic pressure ----------------
subplot(2,3,4);

plot(tAll/60,qDynArr,'LineWidth',1.2);
grid on;

xlabel('Time [min]');
ylabel('Dynamic pressure q [Pa]');
title('Aerodynamic loading');

% ---------------- Wind ----------------
subplot(2,3,5);

plot(altitude/1000,windArr(:,1),'LineWidth',1.1);
hold on;
plot(altitude/1000,windArr(:,2),'LineWidth',1.1);
plot(altitude/1000,windArr(:,3),'LineWidth',1.1);

grid on;
xlabel('Altitude [km]');
ylabel('Wind [m/s]');
legend('Wind East','Wind North','Wind Up','Location','best');
title('Atmospheric wind profile');

% ---------------- Parachute deployment ----------------
subplot(2,3,6);

plot(tAll/60,deployment,'LineWidth',1.3);
grid on;

xlabel('Time [min]');
ylabel('Deployment fraction');
ylim([0 1.05]);
title('Parachute deployment');

%% ========================================================================
% 9) ATTITUDE FIGURE
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','HAB V3 - Attitude', ...
    'Position',[100 100 1250 800]);

subplot(2,2,1);

plot(tAll/60,rad2deg(roll),'LineWidth',1.1);
hold on;
plot(tAll/60,rad2deg(pitch),'LineWidth',1.1);
plot(tAll/60,rad2deg(yaw),'LineWidth',1.1);

grid on;
xlabel('Time [min]');
ylabel('Angle [deg]');
legend('Roll','Pitch','Yaw','Location','best');
title('Attitude');

subplot(2,2,2);

plot(tAll/60,rad2deg(wx),'LineWidth',1.1);
hold on;
plot(tAll/60,rad2deg(wy),'LineWidth',1.1);
plot(tAll/60,rad2deg(wz),'LineWidth',1.1);

grid on;
xlabel('Time [min]');
ylabel('\omega [deg/s]');
legend('\omega_x','\omega_y','\omega_z','Location','best');
title('Body angular velocity');

subplot(2,2,3);

semilogy(tAll/60,max(rhoArr,1e-12),'LineWidth',1.2);
grid on;
xlabel('Time [min]');
ylabel('\rho [kg/m^3]');
title('Atmospheric density');

subplot(2,2,4);

plot(tAll/60,gravityArr,'LineWidth',1.2);
grid on;
xlabel('Time [min]');
ylabel('g [m/s^2]');
title('Altitude-dependent gravity');

%% ========================================================================
% 10) FORCE FIGURE
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','HAB V3 - Forces', ...
    'Position',[100 100 1250 800]);

subplot(2,2,1);

plot(tAll/60,buoyancyArr,'LineWidth',1.2);
grid on;
xlabel('Time [min]');
ylabel('Buoyancy [N]');
title('Balloon buoyancy');

subplot(2,2,2);

plot(tAll/60,dragBalloon,'LineWidth',1.2);
hold on;
plot(tAll/60,dragChute,'LineWidth',1.2);
plot(tAll/60,dragBody,'LineWidth',1.2);

grid on;
xlabel('Time [min]');
ylabel('Drag magnitude [N]');
legend('Balloon','Parachute','CubeSat','Location','best');
title('Aerodynamic forces');

subplot(2,2,3);

plot(tAll/60,relSpeedArr,'LineWidth',1.2);
hold on;
plot(tAll/60,speedGround,'LineWidth',1.1);

grid on;
xlabel('Time [min]');
ylabel('Speed [m/s]');
legend('Relative air speed','Ground speed','Location','best');
title('Relative vs ground speed');

subplot(2,2,4);

plot(tAll/60,rad2deg(wMag),'LineWidth',1.2);
grid on;
xlabel('Time [min]');
ylabel('|\omega| [deg/s]');
title('Tumbling rate');

%% ========================================================================
% 11) ATMOSPHERE FIGURE
% ========================================================================

hGrid = linspace(0,max(30000,burstAlt),300)';

Tg = zeros(size(hGrid));
Pg = zeros(size(hGrid));
rg = zeros(size(hGrid));
ag = zeros(size(hGrid));

for k = 1:numel(hGrid)
    [Tg(k),Pg(k),rg(k),ag(k),~] = ...
        atmosphereModel(hGrid(k),p);
end

figure( ...
    'Color','w', ...
    'Name','HAB V3 - Atmosphere', ...
    'Position',[120 120 1200 750]);

subplot(2,2,1);
plot(hGrid/1000,Tg,'LineWidth',1.2);
grid on;
xlabel('Altitude [km]');
ylabel('Temperature [K]');
title('Atmospheric temperature');

subplot(2,2,2);
semilogy(hGrid/1000,Pg,'LineWidth',1.2);
grid on;
xlabel('Altitude [km]');
ylabel('Pressure [Pa]');
title('Atmospheric pressure');

subplot(2,2,3);
semilogy(hGrid/1000,rg,'LineWidth',1.2);
grid on;
xlabel('Altitude [km]');
ylabel('\rho [kg/m^3]');
title('Atmospheric density');

subplot(2,2,4);
plot(hGrid/1000,ag,'LineWidth',1.2);
grid on;
xlabel('Altitude [km]');
ylabel('Sound speed [m/s]');
title('Speed of sound');

%% ========================================================================
% 12) OPTIONAL ANIMATION
% ========================================================================
%
% Animation is intentionally simple and lightweight. Set false if not
% wanted. The physics simulation itself is independent of this section.

makeAnimation = true;

if makeAnimation

    figure( ...
        'Color','w', ...
        'Name','HAB V3 - 6DOF Animation', ...
        'Position',[100 80 1450 750]);

    ax1 = subplot(1,2,1);

    plot3( ...
        XAll(:,1)/1000, ...
        XAll(:,2)/1000, ...
        altitude/1000, ...
        'LineWidth',0.8);

    hold(ax1,'on');
    grid(ax1,'on');

    bodyPlot = plot3( ...
        XAll(1,1)/1000, ...
        XAll(1,2)/1000, ...
        XAll(1,3)/1000, ...
        'ks', ...
        'MarkerSize',10, ...
        'MarkerFaceColor','k');

    xlabel(ax1,'East [km]');
    ylabel(ax1,'North [km]');
    zlabel(ax1,'Altitude [km]');
    title(ax1,'HAB / CubeSat trajectory');
    view(ax1,35,25);

    ax2 = subplot(1,2,2);
    axis(ax2,'equal');
    axis(ax2,[-1 1 -1 1 -1 1]);
    grid(ax2,'on');
    xlabel(ax2,'Body X');
    ylabel(ax2,'Body Y');
    zlabel(ax2,'Body Z');
    title(ax2,'CubeSat body attitude');

    [cv,cf] = cubeGeometry(p.bodyDims);

    cubePatch = patch( ...
        ax2, ...
        'Vertices',cv, ...
        'Faces',cf, ...
        'FaceAlpha',0.75, ...
        'FaceColor',[0.75 0.75 0.75], ...
        'EdgeColor','k');

    drawnow;

    frameIdx = round(linspace(1,N,min(350,N)));

    for kk = frameIdx

        set(bodyPlot, ...
            'XData',XAll(kk,1)/1000, ...
            'YData',XAll(kk,2)/1000, ...
            'ZData',XAll(kk,3)/1000);

        q = XAll(kk,7:10)';
        R = quatToRotm(q);

        rv = (R*cv')';

        set(cubePatch,'Vertices',rv);

        title(ax1, ...
            sprintf('t = %.1f min | h = %.2f km | V_{rel} = %.1f m/s', ...
            tAll(kk)/60,altitude(kk)/1000,relSpeedArr(kk)));

        title(ax2, ...
            sprintf('Roll %.1f° | Pitch %.1f° | Yaw %.1f°', ...
            rad2deg(roll(kk)), ...
            rad2deg(pitch(kk)), ...
            rad2deg(yaw(kk))));

        drawnow limitrate;

    end
end

%% ========================================================================
% LOCAL FUNCTIONS
% ========================================================================

function dX = ascentDynamics(t,X,p)

    r = X(1:3);
    v = X(4:6);
    q = normalizeQuaternion(X(7:10));
    w = X(11:13);

    z = max(r(3),0);

    [T,P,rho,~,~] = atmosphereModel(z,p);
    g = gravityAtAltitude(z,p);

    [Vb,db,~,~] = balloonProperties(z,p);

    wind = windModel(z,t,p);
    vrel = v - wind;
    Vrel = norm(vrel);

    % Balloon aerodynamic drag.
    A_balloon = pi*(db/2)^2;

    if Vrel > 1e-10
        Fdrag = ...
            -0.5*rho*p.Cd_balloon*A_balloon*Vrel*vrel;
    else
        Fdrag = zeros(3,1);
    end

    Fbuoy = [0;0;rho*Vb*g];

    Fgravity = [0;0;-p.m_ascent*g];

    % Coriolis acceleration in local ENU frame.
    aCoriolis = coriolisAcceleration(v,p);

    Fcoriolis = p.m_ascent*aCoriolis;

    Ftotal = Fbuoy + Fgravity + Fdrag + Fcoriolis;

    a = Ftotal/p.m_ascent;

    % Attitude torques.
    qR = quatToRotm(q);

    vBody = qR'*vrel;

    Fbody = bodyAeroForce(vBody,rho,p);
    tauAero = cross(p.r_cp_body,Fbody);

    rEarth = [r(1);r(2);p.Re+z];
    tauGG = gravityGradientTorque(q,rEarth,p);

    tauDamp = atmosphericAttitudeDamping(w,rho,p);

    tau = tauAero + tauGG + tauDamp + p.residualTorque;

    wdot = rigidBodyAngularAcceleration(w,tau,p.I_body);

    qdot = quaternionKinematics(q,w);

    dX = [ ...
        v;
        a;
        qdot;
        wdot ];

    %#ok<NASGU>
    T = T; P = P;
end

function dX = descentDynamics(t,X,p)

    r = X(1:3);
    v = X(4:6);
    q = normalizeQuaternion(X(7:10));
    w = X(11:13);

    z = max(r(3),0);

    [~,~,rho,~,~] = atmosphereModel(z,p);
    g = gravityAtAltitude(z,p);

    wind = windModel(z,t,p);
    vrel = v - wind;
    Vrel = norm(vrel);

    dep = parachuteDeployment(t,p);

    Cd = p.Cd_chute_max*dep;
    Aeff = p.A_chute*dep;

    if Vrel > 1e-10
        Fchute = ...
            -0.5*rho*Cd*Aeff*Vrel*vrel;
    else
        Fchute = zeros(3,1);
    end

    Fgravity = [0;0;-p.m_descent*g];

    aCoriolis = coriolisAcceleration(v,p);
    Fcoriolis = p.m_descent*aCoriolis;

    % CubeSat body aerodynamic force.
    R = quatToRotm(q);
    vBody = R'*vrel;

    FbodyBody = bodyAeroForce(vBody,rho,p);
    FbodyWorld = R*FbodyBody;

    Ftotal = ...
        Fgravity + ...
        Fchute + ...
        FbodyWorld + ...
        Fcoriolis;

    a = Ftotal/p.m_descent;

    % Torque from parachute attachment point.
    FchuteBody = R'*Fchute;
    tauChute = cross(p.r_chute_body,FchuteBody);

    % CubeSat aerodynamic CP torque.
    tauAero = cross(p.r_cp_body,FbodyBody);

    rEarth = [r(1);r(2);p.Re+z];

    tauGG = gravityGradientTorque(q,rEarth,p);

    tauDamp = atmosphericAttitudeDamping(w,rho,p);

    tau = ...
        tauChute + ...
        tauAero + ...
        tauGG + ...
        tauDamp + ...
        p.residualTorque;

    wdot = rigidBodyAngularAcceleration(w,tau,p.I_body);

    qdot = quaternionKinematics(q,w);

    dX = [ ...
        v;
        a;
        qdot;
        wdot ];

end

function [value,isterminal,direction] = burstEvent(~,X,p)

    z = max(X(3),0);

    [~,d,~,~] = balloonProperties(z,p);

    value = d - p.burstDiameter;

    isterminal = 1;
    direction = 1;

end

function [value,isterminal,direction] = groundEvent(~,X)

    value = X(3);

    isterminal = 1;
    direction = -1;

end

function [V,d,mHe,ratio] = balloonProperties(z,p)

    [T,P,~,~,~] = atmosphereModel(z,p);

    mHe = p.m_he;

    V = mHe*p.R_he*T/P;

    d = (6*V/pi)^(1/3);

    ratio = V/((pi/6)*p.initialDiameter^3);

end

function dep = parachuteDeployment(t,p)

    if t <= p.burstTime
        dep = 0;
        return;
    end

    s = (t-p.burstTime)/p.chuteDeployDuration;

    s = min(max(s,0),1);

    % Smoothstep: zero slope at start/end -> no mathematical step shock.
    smooth = s*s*(3-2*s);

    % Reefing keeps the first instant small but nonzero.
    dep = p.chuteReefFraction + ...
          (1-p.chuteReefFraction)*smooth;

    if s <= 0
        dep = 0;
    end

end

function w = windModel(z,t,p)

    % Smooth wind shear. No random discontinuities are used inside ODE45.

    h = z/1000;

    base = 5.0 + 0.75*h;

    % Vertical shear rotation.
    dirDeg = ...
        230 + ...
        35*tanh((h-10)/8) + ...
        8*sin(h/4);

    dir = deg2rad(dirDeg);

    wx = base*cos(dir);
    wy = base*sin(dir);

    % Smooth gust components.
    gustX = 3.0*sin(2*pi*t/180 + h/5);
    gustY = 2.5*cos(2*pi*t/230 + h/7);

    % Very small vertical atmospheric motion.
    wz = 0.15*sin(2*pi*t/300 + h/6);

    w = [ ...
        wx + gustX;
        wy + gustY;
        wz ];

    %#ok<NASGU>
    p = p;

end

function aC = coriolisAcceleration(v,p)

    Omega = [ ...
        0;
        p.omegaEarth*cos(p.latitude);
        p.omegaEarth*sin(p.latitude) ];

    aC = -2*cross(Omega,v);

end

function g = gravityAtAltitude(z,p)

    r = p.Re + max(z,0);

    g = p.mu/r^2;

end

function tau = gravityGradientTorque(q,rEarth,p)

    q = normalizeQuaternion(q);

    R = quatToRotm(q);

    rhatWorld = rEarth/norm(rEarth);

    rhatBody = R'*rhatWorld;

    I = p.I_body;

    % tau_gg = 3 mu/r^3 * (rhat_body x I*rhat_body)
    tau = ...
        3*p.mu/(norm(rEarth)^3) * ...
        cross(rhatBody,I*rhatBody);

end

function tau = atmosphericAttitudeDamping(w,rho,p)

    rhoRef = 1.225;

    rhoNorm = min(max(rho/rhoRef,0),1);

    % Quadratic-like aerodynamic rotational damping.
    tau = -p.c_damp*rhoNorm*norm(w)*w;

end

function Fbody = bodyAeroForce(vBody,rho,p)

    vx = vBody(1);
    vy = vBody(2);
    vz = vBody(3);

    dx = p.bodyDims(1);
    dy = p.bodyDims(2);
    dz = p.bodyDims(3);

    Ax = dy*dz;
    Ay = dx*dz;
    Az = dx*dy;

    K = 0.5*rho*p.Cd_body;

    Fx = -K*Ax*abs(vx)*vx;
    Fy = -K*Ay*abs(vy)*vy;
    Fz = -K*Az*abs(vz)*vz;

    Fbody = [Fx;Fy;Fz];

end

function wdot = rigidBodyAngularAcceleration(w,tau,I)

    H = I*w;

    gyro = cross(w,H);

    wdot = I\(tau-gyro);

end

function qdot = quaternionKinematics(q,w)

    q = normalizeQuaternion(q);

    qw = q(1);
    qx = q(2);
    qy = q(3);
    qz = q(4);

    wx = w(1);
    wy = w(2);
    wz = w(3);

    % qdot = 1/2 * Omega(w) * q
    qdot = 0.5*[ ...
        -qx*wx - qy*wy - qz*wz;
         qw*wx + qy*wz - qz*wy;
         qw*wy + qz*wx - qx*wz;
         qw*wz + qx*wy - qy*wx ];

end

function q = normalizeQuaternion(q)

    q = q(:);

    n = norm(q);

    if n < 1e-12
        q = [1;0;0;0];
    else
        q = q/n;
    end

end

function R = quatToRotm(q)

    q = normalizeQuaternion(q);

    qw = q(1);
    qx = q(2);
    qy = q(3);
    qz = q(4);

    R = [ ...
        1-2*(qy^2+qz^2), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw);
        2*(qx*qy+qz*qw), 1-2*(qx^2+qz^2),   2*(qy*qz-qx*qw);
        2*(qx*qz-qy*qw), 2*(qy*qz+qx*qw),   1-2*(qx^2+qy^2) ];

end

function [roll,pitch,yaw] = quaternionToEuler(q)

    R = quatToRotm(q);

    pitch = asin(max(-1,min(1,-R(3,1))));

    roll = atan2(R(3,2),R(3,3));

    yaw = atan2(R(2,1),R(1,1));

end

function [verts,faces] = cubeGeometry(dims)

    hx = dims(1)/2;
    hy = dims(2)/2;
    hz = dims(3)/2;

    verts = [ ...
        -hx -hy -hz;
         hx -hy -hz;
         hx  hy -hz;
        -hx  hy -hz;
        -hx -hy  hz;
         hx -hy  hz;
         hx  hy  hz;
        -hx  hy  hz ];

    faces = [ ...
        1 2 3 4;
        5 6 7 8;
        1 2 6 5;
        2 3 7 6;
        3 4 8 7;
        4 1 5 8 ];

end

function [T,P,rho,a,muAir] = atmosphereModel(z,p)

    % 1976 Standard Atmosphere approximation, 0-47 km.
    %
    % Layer boundaries:
    %   0-11 km   L=-6.5 K/km
    %   11-20 km  L=0
    %   20-32 km  L=+1.0 K/km
    %   32-47 km  L=+2.8 K/km

    z = min(max(z,0),47000);

    Rair = 287.05287;
    gamma = 1.4;
    g = p.g0;

    hBase = [ ...
         0;
        11;
        20;
        32;
        47 ]*1000;

    lapse = [ ...
        -0.0065;
         0.0000;
         0.0010;
         0.0028 ];

    Tbase = zeros(5,1);
    Pbase = zeros(5,1);

    Tbase(1) = 288.15;
    Pbase(1) = 101325;

    for i = 1:4

        dz = hBase(i+1)-hBase(i);
        Tbase(i+1) = Tbase(i)+lapse(i)*dz;

        if abs(lapse(i)) < 1e-14
            Pbase(i+1) = Pbase(i)* ...
                exp(-g*dz/(Rair*Tbase(i)));
        else
            Pbase(i+1) = Pbase(i)* ...
                (Tbase(i+1)/Tbase(i))^ ...
                (-g/(Rair*lapse(i)));
        end

    end

    idx = find(hBase <= z,1,'last');

    if idx >= 5
        idx = 4;
    end

    dz = z-hBase(idx);

    if abs(lapse(idx)) < 1e-14

        T = Tbase(idx);

        P = Pbase(idx)* ...
            exp(-g*dz/(Rair*T));

    else

        T = Tbase(idx)+lapse(idx)*dz;

        P = Pbase(idx)* ...
            (T/Tbase(idx))^ ...
            (-g/(Rair*lapse(idx)));

    end

    rho = P/(Rair*T);

    a = sqrt(gamma*Rair*T);

    % Sutherland viscosity.
    mu0 = 1.716e-5;
    Tref = 273.15;
    S = 110.4;

    muAir = mu0*(T/Tref)^(3/2)* ...
        (Tref+S)/(T+S);

end
