clear;
close all;
data_prefix = "mission_data/";
% plotted_file = "dan_aaron_facingeachother.csv";
% plotted_file = "dan_aaron_parallel.csv";
plotted_file = "dan_aaron_facing_away.csv";
data = readmatrix(data_prefix + plotted_file);

% Initialize data
time = data(:, 1);
wr_pos = data(:, 2:3);
t2_pos = data(:, 4:5);
n_rows = length(time);

figure
surface([wr_pos(:, 1), wr_pos(:, 1)], [wr_pos(:, 2), wr_pos(:, 2)], zeros(numel(wr_pos(:, 1)), 2), [time, time], "FaceColor", "None", "EdgeColor", "interp", "LineStyle", "-", "LineWidth", 2)
hold on
surface([t2_pos(:, 1), t2_pos(:, 1)], [t2_pos(:, 2), t2_pos(:, 2)], zeros(numel(t2_pos(:, 1)), 2), [time, time], "FaceColor", "None", "EdgeColor", "interp", "LineStyle", "-.", "LineWidth", 2)
colorbar = colorbar;
colorbar.Label.String = "Time Elapsed [s]";

vertices = [400, 400; 3200, 400; 4400, 1300; 4400, 2200; 400, 2200];
bounds = [vertices; vertices(1, :)];
b = plot(bounds(:, 1), bounds(:, 2), "k");

c = plot(NaN, NaN, "c-");
e = plot(NaN, NaN, "c-.");

title("Pursuit-Evasion Game Trajectories")
xlabel("x [mm]")
ylabel("y [mm]")
legend([c, e, b], ["Chaser", "Evader", "Boundary"])
axis equal
grid on

% Outcome
for i = 1 : n_rows
    dist(i) = norm(wr_pos(i, :) - t2_pos(i, :));
end
disp(dist(end))
figure
plot(time, dist)
grid on
xlabel("Time [s]")
ylabel("Distance [mm]")
title("Distance Between Evader and Chaser over Time")
hold on
yline(200, "r--")
legend("Distance", "Cutoff")