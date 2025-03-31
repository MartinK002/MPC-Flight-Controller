clc
clear
%% Početni uvjeti
x0 = [85; 
      0;
      0;
      0;
      0;
      0;
      0;
      0.1;
      0];

u = [0;
     -0.1;
     0;
     0.08;
     0.08];
 
Tsim = 3*60;

%% Simulacija

out = sim('RCAM_simulacija.slx')
figure(1)
%X = [u v w p q r fi theta psi]
subplot(3,3,1)
plot(out.tout, out.x(:,1), out.tout, out.xs(:,1), '--')
xlabel('Vrijeme (s)')
ylabel('u (m/s)')
grid on

subplot(3,3,4)
plot(out.tout, out.x(:,2), out.tout, out.xs(:,2), '--')
xlabel('Vrijeme (s)')
ylabel('v (m/s)')
grid on

subplot(3,3,7)
plot(out.tout, out.x(:,3), out.tout, out.xs(:,3), '--')
xlabel('Vrijeme (s)')
ylabel('w (m/s)')
grid on

subplot(3,3,2)
plot(out.tout, out.x(:,4), out.tout, out.xs(:,4), '--')
xlabel('Vrijeme (s)')
ylabel('p (rad/s)')
grid on

subplot(3,3,5)
plot(out.tout, out.x(:,5), out.tout, out.xs(:,5), '--')
xlabel('Vrijeme (s)')
ylabel('q (rad/s)')
grid on

subplot(3,3,8)
plot(out.tout, out.x(:,6), out.tout, out.xs(:,6), '--')
xlabel('Vrijeme (s)')
ylabel('r (rad/s)')
grid on

subplot(3,3,3)
plot(out.tout, out.x(:,7), out.tout, out.xs(:,7), '--')
xlabel('Vrijeme (s)')
ylabel('fi (rad)')
grid on

subplot(3,3,6)
plot(out.tout, out.x(:,8), out.tout, out.xs(:,8), '--')
xlabel('Vrijeme (s)')
ylabel('theta (rad)')
grid on

subplot(3,3,9)
plot(out.tout, out.x(:,9), out.tout, out.xs(:,9), '--')
xlabel('Vrijeme (s)')
ylabel('psi (rad)')
grid on

