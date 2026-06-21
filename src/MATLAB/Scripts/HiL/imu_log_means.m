clc
clear all
close all

imumeas = readmatrix('IMU_log.txt');

accel = imumeas(:,1:3);
accel(:,3) = accel(:,3) + 9.81;

gyro = imumeas(:,4:6);

mean(accel)
mean(gyro)