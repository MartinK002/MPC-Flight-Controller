function alfa_dot = alfa_dot_calc(u,w, du,dw)

alfa_dot = (u * dw - w * du) / (u^2 + w^2);
end

