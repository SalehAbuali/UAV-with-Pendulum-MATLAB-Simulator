%% -----------UAV Carrying a Suspended Load Plotting code------------%
%--------- Saleh ABUALI, Gipsa-Lab, Grenoble INP - UGA
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


close all;

%% --- Constants / Setup (N fixed) ---

v = [1 1 1];           % 3D View setting
limits=[-1 1, -1 1, 0.3 2];
N = 1;                 % fixed to single UAV
Force_plot = 0;        % set 1 to show controller/tension forces
V_ext = 0.2;           % force vectors length (scaling)

Al = 0.06;             % arm length
l2 = 0.077;            % frame length
a  = 1 / sqrt(2);

C = [0 0 0 ; 1 0 0 ; 0 1 0 ; 0 0 1 ; 1 0 1];  % marker colors

%% --- UAV Data Extraction ---
time = out.UAV_pos.Time;

UAV          = zeros(length(time),3,N);
UAV_euler    = zeros(length(time),3,N);
pk           = zeros(length(time),3,N);
Tention      = zeros(length(time),3,N);
F_Controller = zeros(length(time),3,N);   % keep name for compatibility
Thrust       = zeros(length(time),1,N);
Load_pos     = zeros(length(time),3);     % kept name

for n = 1:N
    st = 1 + (n-1)*3;
    en = st + 2;

    UAV(:,1:3,n)       = out.UAV_pos.Data(:,st:en);
    UAV_euler(:,1:3,n) = out.UAV_euler.Data(:,st:en);
    pk(:,1:3,n)        = out.Load_pk.Data(:,st:en);
    Tention(:,1:3,n)   = out.UAV_Tention.Data(:,st:en);
    % F_Controller(:,1:3,n) = out.UAV_F_controller.Data(:,st:en); % uncomment if available
    Thrust(:,n)        = out.UAV_Thrust.Data(:,n);
end

%% --- 3D Plotting (single UAV) ---
fig = figure('Units','pixels','Position',[100,100,1.5*1.6*1280,1.5*720]);

% --- Tracking frame settings (tweak as needed) ---
track_pad   = 0.25;          % extra margin [m] added around extents
min_span    = [0.8 0.8 0.6]; % minimum window size in x,y,z [m]
smooth_alpha = 0.15;         % 0=no smoothing, 1=full smoothing of center
center_prev = [];            % will be set on first iteration

% for i = 1:10:length(time)
for i = 1300:10:5000
    clf; hold on;

        n = 1;
        euler = [UAV_euler(i,1,n), UAV_euler(i,2,n), UAV_euler(i,3,n)];
        Rot   = rotation_matrix_from_Euler_123(euler);

        rotor1 = UAV(i,:,n) + (Rot * [ Al*a;  Al*a; 0])';
        rotor2 = UAV(i,:,n) + (Rot * [ Al*a; -Al*a; 0])';
        rotor3 = UAV(i,:,n) + (Rot * [-Al*a; -Al*a; 0])';
        rotor4 = UAV(i,:,n) + (Rot * [-Al*a;  Al*a; 0])';

        point1 = UAV(i,:,n) + (Rot * [ l2;  l2; 0])';
        point2 = UAV(i,:,n) + (Rot * [ l2; -l2; 0])';
        point3 = UAV(i,:,n) + (Rot * [-l2; -l2; 0])';
        point4 = UAV(i,:,n) + (Rot * [-l2;  l2; 0])';

        Xpos = [UAV(i,1,n) rotor1(1) rotor2(1) rotor3(1) rotor4(1)];
        Ypos = [UAV(i,2,n) rotor1(2) rotor2(2) rotor3(2) rotor4(2)];
        Zpos = [UAV(i,3,n) rotor1(3) rotor2(3) rotor3(3) rotor4(3)];

        scatter3(Xpos, Ypos, Zpos, 75, C, 'filled');

        % Mambo frame lines
        plot3([UAV(i,1,n) rotor1(1)],[UAV(i,2,n) rotor1(2)],[UAV(i,3,n) rotor1(3)]);
        plot3([UAV(i,1,n) rotor2(1)],[UAV(i,2,n) rotor2(2)],[UAV(i,3,n) rotor2(3)]);
        plot3([UAV(i,1,n) rotor3(1)],[UAV(i,2,n) rotor3(2)],[UAV(i,3,n) rotor3(3)]);
        plot3([UAV(i,1,n) rotor4(1)],[UAV(i,2,n) rotor4(2)],[UAV(i,3,n) rotor4(3)]);

        plot3([point1(1) point2(1)],[point1(2) point2(2)],[point1(3) point2(3)]);
        plot3([point2(1) point3(1)],[point2(2) point3(2)],[point2(3) point3(3)]);
        plot3([point3(1) point4(1)],[point3(2) point4(2)],[point3(3) point4(3)]);
        plot3([point4(1) point1(1)],[point4(2) point1(2)],[point4(3) point1(3)]);

        text(UAV(i,1,n), UAV(i,2,n)+0.12, UAV(i,3,n)+0.1, [num2str(n)], ...
             'HorizontalAlignment','left','FontSize',20);

        % cable segment
        plot3([UAV(i,1,n) pk(i,1,n)], [UAV(i,2,n) pk(i,2,n)], [UAV(i,3,n) pk(i,3,n)], 'LineWidth',2);

        % Force Plotting
        if Force_plot == 1
            if norm(F_Controller(i,1:2,n)) > 0
                F_norm = V_ext .* F_Controller(i,1:2,n) ./ norm(F_Controller(i,1:2,n));
            else
                F_norm = [0 0];
            end
            if norm(Tention(i,1:2,n)) > 0
                Tention_norm = V_ext .* -Tention(i,1:2,n) ./ norm(Tention(i,1:2,n));
            else
                Tention_norm = [0 0];
            end

            quiver3(UAV(i,1,n), UAV(i,2,n), UAV(i,3,n), F_norm(1),     F_norm(2),     0, 'r','LineWidth',1.2);
            quiver3(UAV(i,1,n), UAV(i,2,n), UAV(i,3,n), Tention_norm(1),Tention_norm(2),0, 'g','LineWidth',1.2);

            fx = Thrust(i,n)*cos(UAV_euler(i,1,n))*sin(UAV_euler(i,2,n));
            fy = Thrust(i,n)*sin(UAV_euler(i,1,n));

            text(UAV(i,1,n)+F_norm(1),      UAV(i,2,n)+F_norm(2),      UAV(i,3,n), ...
                 ['F_{2_{xy}} = ' num2str(round(norm([fx,fy]),3)) ' N'], ...
                 'HorizontalAlignment','left','FontSize',10);

            text(UAV(i,1,n)+Tention_norm(1),UAV(i,2,n)+Tention_norm(2),UAV(i,3,n), ...
                 ['T_{x,y}' num2str(n) ' = ' num2str(round(norm(Tention(i,1:2,n)),3)) ' N'], ...
                 'HorizontalAlignment','left','FontSize',10);
        end
    

    % Load point (N=1 only)
    scatter3(pk(i,1,1), pk(i,2,1), pk(i,3,1), 150, [1 1 0],'filled');

    % View and cosmetics
    axis(limits);
    view(v);
    plot(0,0,'k*');
    title(['Time t = ', num2str(time(i))]);
    grid on; hold off;
    pause(0.02);
end

return;

%% --- MAMBO 1 Plotting (kept variable names/structure) ---
figure();
subplot(311); sgtitle("MAMBO 1  Position response in E");
plot(time, x_ref); hold on; plot(time, UAV(1,n)); grid on; legend("x_{ref}", "x"), xlabel("Time [s]"); ylabel("Position [m]");
ylim([min(UAV(1,n))-0.2*max(UAV(1,n)) max(UAV(1,n))+0.2*max(UAV(1,n))]);

subplot(312);
plot(time, y_ref); hold on; plot(time, UAV(2,n)); grid on; legend("y_{ref}", "y"), xlabel("Time [s]"); ylabel("Position [m]");
ylim([min(UAV(2,n))-0.2*max(UAV(2,n)) max(UAV(2,n))+0.2*max(UAV(2,n))]);

subplot(313);
plot(time, z_ref); hold on; plot(time, UAV(3,n)); grid on; legend("z_{ref}", "z"), xlabel("Time [s]"); ylabel("Position [m]");
ylim([min(UAV(3,n))-0.2*max(UAV(3,n)) max(UAV(3,n))+0.2*max(UAV(3,n))]);

figure();
sgtitle("MAMBO 1 Angular response in E (Euler X-Y-Z)");
subplot(311);
plot(time, phi_ref); hold on; plot(time, UAV_euler(1,n)); grid on; legend("\phi_{ref}", "\phi"), xlabel("Time [s]"); ylabel("Attitude [rad]");
subplot(312);
plot(time, theta_ref); hold on; plot(time, UAV_euler(2,n)); grid on; legend("\theta_{ref}", "\theta"), xlabel("Time [s]"); ylabel("Attitude [rad]");
subplot(313);
plot(time, psi_ref); hold on; plot(time, UAV_euler(3,n)); grid on; legend("\psi_{ref}", "\psi"), xlabel("Time [s]"); ylabel("Attitude [rad]");

figure();
sgtitle("MAMBO1 3D Position response in E");
plot3(UAV(1,n), UAV(2,n), UAV(3,n)); hold on; grid on; plot3(x_ref, y_ref, z_ref);
legend("Measured trajectory", "Desired trajectory");
xlabel("Position x [m]"); ylabel("Position y [m]"); zlabel("Position z [m]");

%% --- Helper ---
function R = rotation_matrix_from_Euler_123(input) 
    phi   = input(1);
    theta = input(2);
    psi   = input(3);
    R = [ cos(theta)*cos(psi),  sin(phi)*sin(theta)*cos(psi)-cos(phi)*sin(psi),  cos(phi)*sin(theta)*cos(psi)+sin(psi)*sin(phi);
          cos(theta)*sin(psi),  sin(phi)*sin(theta)*sin(psi)+cos(phi)*cos(psi),  cos(phi)*sin(theta)*sin(psi)-sin(phi)*cos(psi);
         -sin(theta),           sin(phi)*cos(theta),                             cos(phi)*cos(theta) ];
end
