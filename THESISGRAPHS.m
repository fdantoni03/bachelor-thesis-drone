%% Steady state time

Xtarg = Xtar+10^-100;
ttss = 10;

% Calculate the error for the first 6 states (position and orientation)
error = calculate_error(X(: ,[1, 2, 3, 6]), Xtarg);

% Find the first time the error is below 5% and holds for at least 10 seconds
threshold = 0.05;  % 5% error
error_below_threshold = all(error < threshold, 2);  % Check if all states are within threshold

min_time = NaN;  % Initialize minimum time
for i = 1:length(t)
    if error_below_threshold(i)
        % Check if the next ttss seconds also maintain the error below 5%
        time_after = t(i) + ttss;
        time_check = t(t >= time_after);
        error_check = all(error(t >= time_after, :) < threshold, 2);
        
        if ~isempty(time_check) && all(error_check)
            min_time = t(i);
            break;
        end
    end
end

index = find(abs(t - (min_time + ttss)) < 1e-9, 1, 'first');

if isempty(index)
    disp('Not enough time to steady state');
    index = length(t);
    min_time = tmax;
end

%% Plotting States and Inputs in LaTeX Format

f1 = figure;
f2 = figure;

% Figure 1 for State Plot (Position and Angles)
figure(f1)

% Calculate the min and max for each of the first three rows of x
min_vals = min(X(:, 1:3), [], 1);  % Minima of the first 3 rows of each column
max_vals = max(X(:, 1:3), [], 1);  % Maxima of the first 3 rows of each column
v = max(max_vals) - min(min_vals);

% Set a global limit based on the min and max of the first three elements
y_limit = [min(min_vals)-v/4, max(max_vals)+v/4];  % Min and max of all first 3 rows
x_limit = [0, min_time + 10];

% Plot the first subplot for Position (x, y, z)
subplot(2, 3, 1);
plot(t, X(:, 1), 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$x$ ($m$)', 'Interpreter', 'latex');
%title('$x$ vs Time', 'Interpreter', 'latex');
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

subplot(2, 3, 2);
plot(t, X(:, 2), 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$y$ ($m$)', 'Interpreter', 'latex');
%title('$y$ vs Time', 'Interpreter', 'latex');
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

subplot(2, 3, 3);
plot(t, X(:, 3), 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex');
ylabel('$z$ ($m$)', 'Interpreter', 'latex');
%title('$z$ vs Time', 'Interpreter', 'latex');
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

% Angles

% Calculate the min and max for each of the first three rows of angles
min_vals = min(X(:, 4:6), [], 1);  % Minima of the first 3 rows of each column
max_vals = max(X(:, 4:6), [], 1);  % Maxima of the first 3 rows of each column

% Set a global limit based on the min and max of the first three elements
v = max(max_vals) - min(min_vals); 
y_limit = [min(min_vals)-v/4, max(max_vals)+v/4]; % Min and max of all first 3 rows

subplot(2, 3, 4);
plot(t, X(:, 4), 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex','FontSize', 22);
ylabel('roll $(\mathrm{rad})$', 'Interpreter', 'latex','FontSize', 22);
%title('Roll vs Time', 'Interpreter', 'latex','FontSize', 22);
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

subplot(2, 3, 5);
plot(t, X(:, 5), 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex','FontSize', 22);
ylabel('pitch $(\mathrm{rad})$', 'Interpreter', 'latex','FontSize', 22);
%title('Pitch vs Time', 'Interpreter', 'latex','FontSize', 22);
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

subplot(2, 3, 6);
plot(t, X(:, 6), 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex','FontSize', 22);
ylabel('yaw $(\mathrm{rad})$', 'Interpreter', 'latex','FontSize', 22);
%title('Yaw vs Time', 'Interpreter', 'latex','FontSize', 22);
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

% Variance Calculation
X1 = X(:, 1);
X2 = X(:, 2);
X3 = X(:, 3);
X4 = X(:, 4);

std1 = sqrt(var(X1(index:end)));
std2 = sqrt(var(X2(index:end)));
std3 = sqrt(var(X3(index:end)));
std4 = sqrt(var(X4(index:end)));

stdmean = (std1+std2+std3+std4) / 4;

if min_time >= 90
    sgtitle('Not enough time to steady state', 'Interpreter', 'latex','FontSize', 27);
else
    sgtitle(sprintf('Time for pose state errors to stabilize below 5\\%%: %.2f s\nMean std of controlled pose after steady state: %.6f $m$\nDisplacement due to wind: %.3f $m$', min_time - 10, stdmean, max(X(:, 1))), 'Interpreter', 'latex','FontSize', 27);
end

%% Figure 2 for Input Plot
figure(f2)

% Calculate the min and max for each of the first three rows of inputs
min_vals = min(U(:) * 25.3344, [], 1);  % Minima of the first 3 rows of each column
max_vals = max(U(:) * 25.3344, [], 1);  % Maxima of the first 3 rows of each column
v = max(max_vals) - min(min_vals);

% Set a global limit based on the min and max of the first three elements
y_limit = [min(min_vals) - v / 4, max(max_vals) + v / 4];  % Min and max of all first 3 rows

% Rotor inputs
U1 = U(:, 1);
subplot(2, 2, 1);
plot(t, U1 * 25.3344, 'b', 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex','FontSize', 22);
ylabel('input 1 ($W$)', 'Interpreter', 'latex','FontSize', 22);
%title('Rotor 1', 'Interpreter', 'latex','FontSize', 22);
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

U2 = U(:, 2);
subplot(2, 2, 2);
plot(t, U2 * 25.3344, 'm', 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex','FontSize', 22);
ylabel('input 2 ($W$)', 'Interpreter', 'latex','FontSize', 22);
%title('Rotor 2', 'Interpreter', 'latex','FontSize', 22);
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

U3 = U(:, 3);
subplot(2, 2, 3);
plot(t, U3 * 25.3344, 'g', 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex','FontSize', 22);
ylabel('input 3 ($W$)', 'Interpreter', 'latex','FontSize', 22);
%title('Rotor 3', 'Interpreter', 'latex','FontSize', 22);
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

U4 = U(:, 4);
subplot(2, 2, 4);
plot(t, U4 * 25.3344, 'r', 'LineWidth', 3);
xlabel('$t$ (s)', 'Interpreter', 'latex','FontSize', 22);
ylabel('input 4 ($W$)', 'Interpreter', 'latex','FontSize', 22);
%title('Rotor 4', 'Interpreter', 'latex','FontSize', 22);
set(gca, 'GridColor', 'k', 'GridAlpha', 0.5, 'LineWidth', 1);
grid on;
ylim(y_limit);
xlim(x_limit);
set(gca, 'TickLabelInterpreter', 'latex','FontSize', 20); % Set LaTeX for tick labels

%% Consumptions
% --- Constants ---
Total_Thrust = m * g; % Total thrust required (N)

% --- Compute STD of motor inputs (from index onward) ---
std1 = std(U1(index:end));
std2 = std(U2(index:end));
std3 = std(U3(index:end));
std4 = std(U4(index:end));

% Average STD of motor control signals
stdmeank = (std1 + std2 + std3 + std4) / 4;

% --- Compute mean and max control consumption (unitless) ---
meanconk = 4 * mean(abs(U), 'all');          % Mean total control input
maxconk = max(sum(abs(U), 2));               % Max total control input at any timestep

% --- Anonymous function to compute power (W) from total control input ---
compute_power = @(control_total) ...
    (Total_Thrust * sqrt(control_total / (4 * 2 * rho * Area))) + ...
    (4 * Kd * (sqrt(control_total / (4 * Kt))).^3);

% ======================= MEAN CASE =======================
meancon = compute_power(meanconk);

% ======================= MAX CASE =======================
maxcon = compute_power(maxconk);

% ======================= STD CASE (finite difference) =======================
power_hi = compute_power(meanconk + stdmeank);
power_lo = compute_power(max(meanconk - stdmeank, 0));
stdmean = (power_hi - power_lo) / 2;

if min_time >= 90
    sgtitle('Not enough time to steady state', 'Interpreter', 'latex','FontSize', 27);
else
    sgtitle(sprintf('Mean consumption: %.2f $W$\nMax consumption: %.2f $W$\nMean std per motor after steady state: %.4f $W$', meancon, maxcon, stdmean), 'Interpreter', 'latex','FontSize', 27);
end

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

