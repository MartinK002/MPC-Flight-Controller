function [A, B] = num_linearize(x0, u0)
%NUM_LINEARIZE Summary of this function goes here
%   Detailed explanation goes here

global terminate
eps = 1e-6;
n = length(x0);
m = length(u0);

A = zeros(n,n);
B = zeros(n,m);

for i=1:n
    dx = zeros(n,1);
    dx(i) = eps;
    f_plus = RC_MODEL(u0, x0 + dx);
    f_minus = RC_MODEL(u0, x0 - dx);
    A(:, i) = (f_plus - f_minus) / (2 * eps);
end

for j=1:m
    du = zeros(m,1);
    du(j) = eps;
    f_plus = RC_MODEL(u0 + du, x0);
    f_minus = RC_MODEL(u0 - du, x0);
    B(:, j) = (f_plus - f_minus) / (2 * eps);
end

if any(isnan(A(:))) || any(isnan(B(:)))
    error("NaN in A or B");
    terminate = true;
end

end

