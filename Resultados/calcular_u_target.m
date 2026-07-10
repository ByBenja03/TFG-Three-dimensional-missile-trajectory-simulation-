function [u_away, u_toward] = calcular_u_target(t_pos0, crossing_angle_deg)
% Calcula u_target para AWAY y TOWARD con el mismo crossing angle
% respecto al LOS inicial, en el plano horizontal (phi=0).

% Entradas:
%t_pos0:posicion inicial del target [3x1]
%crossing_angle_deg:angulo de cruce respecto al LOS [deg]

% Salidas:
%u_away:vector unitario de velocidad del target alejandose
%u_toward:vector unitario de velocidad del target acercandose


u_pos=t_pos0/norm(t_pos0);
u_LOS_xy=u_pos([1 2])/norm(u_pos([1 2]));

alpha=deg2rad(crossing_angle_deg); %simple rotacion en el plano downragne crossrange
R2=[cos(alpha) -sin(alpha); sin(alpha) cos(alpha)];

u_away_xy=R2*u_LOS_xy;
u_away=[u_away_xy(1); u_away_xy(2); 0];

u_LOS_xy_inv=-u_LOS_xy;
u_toward_xy=R2*u_LOS_xy_inv;
u_toward=[u_toward_xy(1); u_toward_xy(2); 0];
end