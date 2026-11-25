%% Delta_Workspace_Analyzer_Relative.m
% Standalone 3D Workspace Grapher & Relative Optimal Cylinder Calculator
clear; clc; close all;

% =========================================================================
% 1. ROBOT PHYSICAL PARAMETERS (Self-Contained)
% =========================================================================
params.L = 160.0;               % Bicep length [mm]
params.l = 380.0;               % Forearm length [mm]
params.f = 120.0;               % Base radius [mm]
params.e = 40.0;                % Tool plate radius [mm]
params.phi = [0, 120, 240];     % Motor mounting angles [deg]
params.theta_max = 70;          % Below motor plane Mechanical joint maximum [deg]
params.theta_min = -70;         % Above motor plane Mechanical joint minimum [deg]

% =========================================================================
% 2. USER TARGET: DEFINE YOUR RELATIVE WORKING STROKE
% =========================================================================
% Instead of guessing absolute Z coordinates, just define how tall you 
% need your working area to be. The algorithm will find where it fits best.
required_stroke_height = 120;   % [mm] 

fprintf('Searching for the optimal placement of a %d mm tall working stroke...\n', required_stroke_height);

% =========================================================================
% 3. CALCULATE OPTIMAL RELATIVE Z-PLACEMENT
% =========================================================================
best_radius = 0;
optimal_z_top = NaN;
optimal_z_bottom = NaN;

% Slide the required stroke column up and down the Z-axis to find the best fit
z_search_tops = -200:-10:-600; 
r_test = 0:5:400;              % Expand outward in 5mm increments
az_test = 0:15:345;            % 360-degree sweep

for z_top = z_search_tops
    z_bottom = z_top - required_stroke_height;
    z_column_test = z_bottom:15:z_top; 
    
    current_max_radius = 0;
    
    % Grow the cylinder radius at this specific Z-placement
    for r = r_test
        cylinder_fits = true;
        
        for z = z_column_test
            for az = az_test
                x = r * cosd(az);
                y = r * sind(az);
                
                if ~is_reachable(x, y, z, params)
                    cylinder_fits = false; 
                    break; 
                end
            end
            if ~cylinder_fits; break; end
        end
        
        if cylinder_fits
            current_max_radius = r;
        else
            break; % Stop growing once a collision occurs at this Z-placement
        end
    end
    
    % If this Z-placement yields a wider radius than previous checks, save it
    if current_max_radius > best_radius
        best_radius = current_max_radius;
        optimal_z_top = z_top;
        optimal_z_bottom = z_bottom;
    end
end

if best_radius > 0
    fprintf('--> Optimal Placement Found!\n');
    fprintf('--> Top of Stroke (Max Height) = %.1f mm\n', optimal_z_top);
    fprintf('--> Bottom of Stroke (Conveyor) = %.1f mm\n', optimal_z_bottom);
    fprintf('--> Max Usable Width (Diameter) = %.1f mm\n\n', best_radius * 2);
else
    fprintf('--> ERROR: A %d mm stroke is physically impossible to fit anywhere inside this robot.\n\n', required_stroke_height);
end

% =========================================================================
% 4. MAP THE FULL 3D REACHABLE BOUNDARY
% =========================================================================
disp('Mapping the absolute global workspace (this takes ~5 seconds)...');

X_cloud = []; Y_cloud = []; Z_cloud = [];
r_map = 0:15:450;
z_map = -600:15:-100;

for z = z_map
    for r = r_map
        for az = az_test
            x = r * cosd(az);
            y = r * sind(az);
            
            if is_reachable(x, y, z, params)
                X_cloud(end+1) = x;
                Y_cloud(end+1) = y;
                Z_cloud(end+1) = z;
            end
        end
    end
end

% =========================================================================
% 5. 3D VISUALIZATION
% =========================================================================
figure('Name', 'Delta Robot Relative Workspace Analysis', 'Color', 'w', 'Position', [100, 100, 900, 800]);
hold on; grid on; axis equal;
view(45, 30);

% Plot A: Absolute Reachable Envelope (Point Cloud)
scatter3(X_cloud, Y_cloud, Z_cloud, 15, [0.7 0.7 0.7], 'filled', 'MarkerFaceAlpha', 0.2);

% Plot B: The Optimal Safe Cylinder
if best_radius > 0
    [Xc, Yc, Zc] = cylinder(best_radius, 50);
    % Scale the default cylinder to match the dynamically found optimal Z-bounds
    Zc = Zc * (optimal_z_top - optimal_z_bottom) + optimal_z_bottom;
    
    surf(Xc, Yc, Zc, 'FaceColor', [0.2 0.8 0.2], 'EdgeColor', 'none', 'FaceAlpha', 0.8);
    legend('Absolute Physical Limits', sprintf('Optimal Zone (Stroke=%d, R=%.1f)', required_stroke_height, best_radius), 'Location', 'best');
else
    legend('Absolute Physical Limits', 'Location', 'best');
    title('ERROR: Target stroke height exceeds maximum physical capability.');
end

title(sprintf('Delta Robot Workspace (L1=%.0f, L2=%.0f)', params.L, params.l));
xlabel('X [mm]'); ylabel('Y [mm]'); zlabel('Z [mm]');
camlight; lighting gouraud;

% =========================================================================
% 6. KINEMATIC FILTER FUNCTION
% =========================================================================
function valid = is_reachable(x, y, z, params)
    valid = true;
    for i = 1:3
        % Rotate target into local arm frame
        phi = params.phi(i) * pi / 180;
        X =  x * cos(phi) + y * sin(phi);
        Y = -x * sin(phi) + y * cos(phi);
        
        % Accurate spatial mapping for the exact 3D sphere intersection
        Y_eff = Y - (params.f - params.e);
        
        A = -2 * params.L * Y_eff;
        B =  2 * params.L * z;
        C = params.l^2 - params.L^2 - X^2 - Y_eff^2 - z^2;
        
        disc = A^2 + B^2 - C^2;
        if disc < 0
            valid = false; return; 
        end
        
        % Calculate joint angle (Plus root selects the physical "elbow out" assembly)
        t_val = (B + sqrt(disc)) / (A + C);
        q_deg = 2 * atan(t_val) * 180 / pi;
        
        % Enforce physical frame collision limits
        if q_deg < params.theta_min || q_deg > params.theta_max
            valid = false; return;
        end
    end
end