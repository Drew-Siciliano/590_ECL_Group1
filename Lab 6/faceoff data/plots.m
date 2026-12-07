clear; clc; close all;

T1 = readmatrix("chaser1_evader2_round1.csv");
T2 = readmatrix("chaser1_evader2_round2.csv");
T3 = readmatrix("chaser1_evader2_round3.csv");
T4 = readmatrix("chaser2_evader1_round1.csv");
T5 = readmatrix("chaser2_evader1_round2.csv");
T6 = readmatrix("chaser2_evader1_round3.csv");

find(norm(T1(:, 2) - T1(:, 3)))

%% Team 1 chaser, round 1
figure;
plot(T1(:, 2), T1(:, 3), 'r', 'LineWidth', 2);
hold on
plot(T1(:, 4), T1(:, 5), 'b', 'LineWidth', 2);
plot([400 3200 4400 4400 400], [400 400 1300 2200 2200], 'k', 'LineWidth', 3);
xlim([400 4400]);
ylim([400 2200]);
hold off
grid on;
title("Team 1 Chaser, Round 1");
xlabel("x [mm]");
ylabel("y [mm]");

legend("Chaser", "Evader")

%% Team 1 chaser, round 2
figure;
plot(T2(:, 2), T2(:, 3), 'r', 'LineWidth', 2);
hold on
plot(T2(:, 4), T2(:, 5), 'b', 'LineWidth', 2);
plot([400 3200 4400 4400 400], [400 400 1300 2200 2200], 'k', 'LineWidth', 3);
xlim([400 4400]);
ylim([400 2200]);
hold off
grid on;

legend("Chaser", "Evader")

title("Team 1 Chaser, Round 2");
xlabel("x [mm]");
ylabel("y [mm]");



%% Team 1 chaser, round 3
figure;
plot(T3(:, 2), T3(:, 3), 'r', 'LineWidth', 2);
hold on
plot(T3(:, 4), T3(:, 5), 'b', 'LineWidth', 2);
plot([400 3200 4400 4400 400], [400 400 1300 2200 2200], 'k', 'LineWidth', 3);
xlim([400 4400]);
ylim([400 2200]);

hold off
grid on;

legend("Chaser", "Evader")

title("Team 1 Chaser, Round 3");
xlabel("x [mm]");
ylabel("y [mm]");

%% Team 2 chaser, round 1
figure;
plot(T4(:, 2), T4(:, 3), 'r', 'LineWidth', 2);
hold on
plot(T4(:, 4), T4(:, 5), 'b', 'LineWidth', 2);
plot([400 3200 4400 4400 400], [400 400 1300 2200 2200], 'k', 'LineWidth', 3);
xlim([400 4400]);
ylim([400 2200]);
hold off
grid on;

legend("Chaser", "Evader")

title("Team 2 Chaser, Round 1");
xlabel("x [mm]");
ylabel("y [mm]");

%% Team 2 chaser, round 2
figure;
plot(T5(:, 2), T5(:, 3), 'r', 'LineWidth', 2);
hold on
plot(T5(:, 4), T5(:, 5), 'b', 'LineWidth', 2);
plot([400 3200 4400 4400 400], [400 400 1300 2200 2200], 'k', 'LineWidth', 3);
xlim([400 4400]);
ylim([400 2200]);
hold off
grid on;

legend("Chaser", "Evader")

title("Team 2 Chaser, Round 2");
xlabel("x [mm]");
ylabel("y [mm]");

%% Team 2 chaser, round 3
figure;
plot(T6(:, 2), T6(:, 3), 'r', 'LineWidth', 2);
hold on
plot(T6(:, 4), T6(:, 5), 'b', 'LineWidth', 2);
plot([400 3200 4400 4400 400], [400 400 1300 2200 2200], 'k', 'LineWidth', 3);
xlim([400 4400]);
ylim([400 2200]);
hold off
grid on;

legend("Chaser", "Evader")

title("Team 2 Chaser, Round 3");
xlabel("x [mm]");
ylabel("y [mm]");