magData = readmatrix('../../../signals/AK09916 log.txt');
magData = magData./1000;
Ts = 20e-3;

for i = 1:size(magData, 1)
    magData(i, :) = magData(i, :)/ norm(magData(i, :));
end

meanVect = mean(magData)';
sum = 0;
for i = 1:size(magData, 1)
    sum = sum + ( (magData(i, :)' - meanVect)*(magData(i, :)' - meanVect)' );
end

R = 1 / (i - 1) * sum / Ts

magXmean = mean(magData(:,1));
magYmean = mean(magData(:,2));
magZmean = mean(magData(:,3));

magXvar = var(magData(:,1) - magXmean)/ Ts 
magYvar = var(magData(:,2) - magYmean)/ Ts 
magZvar = var(magData(:,3) - magZmean)/ Ts 


figure(1)
subplot(131);
plot(1:size(magData, 1), magData(:,1));
xlabel('N samples');
ylabel('B_x [uT]');
grid on

subplot(132);
plot(1:size(magData, 1), magData(:,2));
xlabel('N samples');
ylabel('B_y [uT]');
grid on

subplot(133);
plot(1:size(magData, 1), magZmean + sqrt(20e-3)*sqrt(magZvar)*randn(size(magData, 1), 1), 'r--')
hold on
plot(1:size(magData, 1), magData(:,3), 'b');
xlabel('N samples');
ylabel('B_z [uT]');



grid on