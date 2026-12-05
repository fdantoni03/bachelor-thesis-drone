dt = 1;
interval = 0.03333;

%% Steady state time
Xtarg = Xtar+10^-100;

% Calculate the error for the first 6 states (position and orientation)
error = calculate_error(X(: ,[1, 2, 3, 6]), Xtarg);

% Find the first time the error is below 5% and holds for at least 10 seconds
threshold = 0.05;  % 5% error
error_below_threshold = all(error < threshold, 2);  % Check if all states are within threshold

min_time = NaN;  % Initialize minimum time
for i = 1:length(t)
    if error_below_threshold(i)
        % Check if the next 10 seconds also maintain the error below 5%
        time_after = t(i) + 10;
        time_check = t(t >= time_after);
        error_check = all(error(t >= time_after, :) < threshold, 2);
        
        if ~isempty(time_check) && all(error_check)
            min_time = t(i);
            break;
        end
    end
end

index = find(abs(t - (min_time + 10)) < 1e-9, 1, 'first');

if isempty(index)
    disp('Not enough time to steady state');
    index = length(t);
    min_time = tmax;
end

%% Call the 3D simulation
drone_3D_simulation(t, X, index, dt, interval);

%% Local Functions
function error = calculate_error(solution, Xtarg)
    % Error calculation for the first 6 states (position and orientation)
    error = abs(solution+10^-100 - transpose(Xtarg));
    
    % Avoid division by zero by handling small target values
    mask = abs(Xtarg) > 1e-6;  % Ignore positions and angles close to zero
    for i = 1:4
        if ~mask(i)
            error(:, i) = 0;  % Set error to 0 for small values of Xtarget
        end
    end
    
    % Normalize by Xtarget for positions/angles where Xtarget is not small
    error = error ./ transpose(Xtarg);
end

%% 3D simulation
function drone_3D_simulation(t, X, index, dt, interval)
    % Initialize figure
    figure('WindowState', 'maximized');
    hold on;
    grid on;
    axis equal;
    
    % Using LaTeX interpreter for labels
    xlabel('$x$', 'Interpreter', 'latex', 'FontSize', 22, 'Color', 'k');
    ylabel('$y$', 'Interpreter', 'latex', 'FontSize', 22, 'Color', 'k');
    zlabel('$z$', 'Interpreter', 'latex', 'FontSize', 22, 'Color', 'k');
    title('3D Drone Simulation', 'Interpreter', 'latex', 'FontSize', 16, 'Color', 'k');
    view(3);

    % Set axis limits dynamically
    max_range_x = max(max(abs(X(:, 1)))) + 0.5;
    max_range_y = max(max(abs(X(:, 2)))) + 0.5;
    max_range_z = max(max(abs(X(:, 3)))) + 0.5;
    %xlim([-max_range_x, max_range_x]);
    %ylim([-max_range_y, max_range_y]);
    %zlim([-0.5, max_range_z]);
    xlim([-max_range_x, 2]);
    ylim([-1, max_range_y]);
    zlim([-0.5, max_range_z]);

    % Use LaTeX for all tick labels and set grid line properties
    ax = gca;
    %set(ax, 'TickLabelInterpreter', 'latex', 'FontSize', 22, 'XColor', 'k', 'YColor', 'k', 'ZColor', 'k', ...
        %'GridColor', 'k', 'GridAlpha', 1, 'LineWidth', 3);
    set(ax, 'TickLabelInterpreter', 'latex', 'FontSize', 22, ...
    'XColor', 'k', 'YColor', 'k', 'ZColor', 'k', ...
    'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1, ...
    'GridLineStyle', '-', 'MinorGridLineStyle', '-'); % Griglia con linee ben definite

    % Drone parameters
    arm_length = 0.225;  % Arm length
    rotor_radius = 0.1;  % Rotor radius

    % Create the drone model
    drone = create_drone(arm_length, rotor_radius);
    
    % Plot trajectory with black color
    trajectory = plot3(NaN, NaN, NaN, 'k--', 'LineWidth', 2.5, 'Color', 'k');
    
    % Animate the drone
    for i = 1:dt:index
        % Extract position and orientation
        pos = X(i, 1:3);
        angles = X(i, 4:6);

        % Update the drone's position and orientation
        update_drone(drone, pos, angles, arm_length, rotor_radius);

        % Update trajectory
        set(trajectory, 'XData', X(1:i, 1), 'YData', X(1:i, 2), 'ZData', X(1:i, 3));

        % Update title with current time
        current_time = t(i);
        title(sprintf('3D Drone Simulation | Time: %.2f s', current_time), 'Interpreter', 'latex', 'FontSize', 27, 'Color', 'k');

        % Pause to create animation effect
        pause(interval);
    end
end


%% Create physical representation
function drone = create_drone(arm_length, rotor_radius)
    hold on;
    
    % Drone body (Flattened Ellipsoid)
    [x, y, z] = ellipsoid(0, 0, 0, 0.1, 0.1, 0.05, 20);
    drone.body = surf(x, y, z, 'EdgeColor', 'none', 'FaceColor', 'k');
    
    % Arms
    drone.arms(1) = plot3([-arm_length, arm_length], [0, 0], [0, 0], 'k-', 'LineWidth', 2);
    drone.arms(2) = plot3([0, 0], [-arm_length, arm_length], [0, 0], 'k-', 'LineWidth', 2);
    
    % Rotors (circles)
    angles = linspace(0, 2*pi, 20);
    x_circle = rotor_radius * cos(angles);
    y_circle = rotor_radius * sin(angles);
    
    drone.rotors(1) = fill3(x_circle + arm_length, y_circle, zeros(size(angles)), 'b');
    drone.rotors(2) = fill3(x_circle - arm_length, y_circle, zeros(size(angles)), 'g');
    drone.rotors(3) = fill3(x_circle, y_circle + arm_length, zeros(size(angles)), 'm');
    drone.rotors(4) = fill3(x_circle, y_circle - arm_length, zeros(size(angles)), 'r');
end

%% Rotation Matrices
function R = euler_to_rotation_matrix(angles)
    roll = angles(1);   % Rotation around X (fixed frame)
    pitch = angles(2);  % Rotation around Y (fixed frame)
    yaw = angles(3);    % Rotation around Z (fixed frame)

    % Rotation matrices for fixed (global) frame ZYX order
    Rz = [cos(yaw), -sin(yaw), 0; 
          sin(yaw),  cos(yaw), 0;
                0,        0,   1];

    Ry = [cos(pitch),  0, sin(pitch);
                   0,  1,         0;
         -sin(pitch),  0, cos(pitch)];

    Rx = [1,         0,          0;
          0, cos(roll), -sin(roll);
          0, sin(roll),  cos(roll)];

    % Apply rotations in fixed ZYX order
    R = Rx * Ry * Rz;  % Fixed-frame transformation
end

function update_drone(drone, pos, angles, arm_length, rotor_radius)
    % Compute rotation matrix using fixed reference frame
    R = euler_to_rotation_matrix(angles);

    % Define arm positions in the fixed frame
    arm_positions = arm_length * [1 0 0; -1 0 0; 0 1 0; 0 -1 0]';

    % Transform arms into global frame
    world_arms = R * arm_positions + pos';

    % Update arm positions
    set(drone.arms(1), 'XData', [world_arms(1, 1), world_arms(1, 2)], ...
                        'YData', [world_arms(2, 1), world_arms(2, 2)], ...
                        'ZData', [world_arms(3, 1), world_arms(3, 2)]);
    
    set(drone.arms(2), 'XData', [world_arms(1, 3), world_arms(1, 4)], ...
                        'YData', [world_arms(2, 3), world_arms(2, 4)], ...
                        'ZData', [world_arms(3, 3), world_arms(3, 4)]);

    % ------ ROTATE AND UPDATE THE BODY ------
    [x, y, z] = ellipsoid(0, 0, 0, 0.1, 0.1, 0.05, 20); % Original shape
    
    % Flatten matrices into vectors
    xyz = [x(:), y(:), z(:)]';  % Shape: (3, N)
    
    % Apply rotation
    rotated_xyz = R * xyz;  % Rotate all points
    
    % Reshape back to 3D grid
    x_rot = reshape(rotated_xyz(1, :), size(x)) + pos(1);
    y_rot = reshape(rotated_xyz(2, :), size(y)) + pos(2);
    z_rot = reshape(rotated_xyz(3, :), size(z)) + pos(3);
    
    % Update the body with the rotated shape
    set(drone.body, 'XData', x_rot, 'YData', y_rot, 'ZData', z_rot);

    % ------ ROTATE AND UPDATE THE ROTORS ------
    rotor_positions = arm_positions;
    rotor_world_positions = R * rotor_positions + pos';

    angles = linspace(0, 2*pi, 20);
    x_circle = rotor_radius * cos(angles);
    y_circle = rotor_radius * sin(angles);
    z_circle = zeros(size(angles)); % Initially at zero height

    for i = 1:4
        center = rotor_world_positions(:, i);
        
        % Combine rotor points into a matrix
        rotor_points = [x_circle; y_circle; z_circle];
        
        % Rotate the rotor circles
        rotated_rotor_points = R * rotor_points;
        
        % Apply translation
        X = rotated_rotor_points(1, :) + center(1);
        Y = rotated_rotor_points(2, :) + center(2);
        Z = rotated_rotor_points(3, :) + center(3);

        % Update rotors
        set(drone.rotors(i), 'XData', X, 'YData', Y, 'ZData', Z);
    end

    drawnow;
end
