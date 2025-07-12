function [alfa_grad, beta_grad] = lin_alfa_beta(u, v, w)
%LIN_ALFA_BETA Summary of this function goes here
%   Detailed explanation goes here
alfa_grad = [-w/(u^2*(w^2/u^2 + 1)), 0,  1/(u*(w^2/u^2 + 1))];
beta_grad = [-(u*v)/((1 - v^2/(u^2 + v^2 + w^2))^(1/2)*(u^2 + v^2 + w^2)^(3/2)), (u^2 + w^2)/(((u^2 + w^2)/(u^2 + v^2 + w^2))^(1/2)*(u^2 + v^2 + w^2)^(3/2)), -(v*w)/((1 - v^2/(u^2 + v^2 + w^2))^(1/2)*(u^2 + v^2 + w^2)^(3/2))];
end

