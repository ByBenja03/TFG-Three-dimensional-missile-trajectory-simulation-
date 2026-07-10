function [m_pos,m_vel,t_pos,t_vel,u_a_t_prev,reactive_state,drone_state] = rk4_step_a_t_actualizado(m_pos,m_vel,a_m_pred,t_pos,t_vel,dt_step,target_params_pred,u_a_t_prev,tnow,reactive_state,drone_state)
Rtm1=t_pos-m_pos; 
R1=norm(Rtm1);
if R1<1e-6
    u_los1=[0;0;0];  
else
    u_los1=Rtm1/R1;
end


%k1
[a_t_1,u_a_t_1,reactive_state,drone_state] = target_maneuver(tnow,t_vel,target_params_pred,u_a_t_prev,reactive_state,R1,u_los1,drone_state);
m_k1_pos = m_vel;  m_k1_vel = a_m_pred;
t_k1_pos = t_vel;  t_k1_vel = a_t_1;

%k2
t_vel_k2 = t_vel + 0.5*dt_step*t_k1_vel;
m_pos_k2 = m_pos + 0.5*dt_step*m_k1_pos;
t_pos_k2 = t_pos + 0.5*dt_step*t_k1_pos;

Rtm2 = t_pos_k2 - m_pos_k2;
R2   = norm(Rtm2);
if R2 < 1e-6
    u_los2 = [0;0;0];
else
    u_los2 = Rtm2 / R2;
end


[a_t_2,u_a_t_2,reactive_state,drone_state] = target_maneuver(tnow + 0.5*dt_step,t_vel_k2,target_params_pred,u_a_t_1,reactive_state,R2,u_los2,drone_state);

m_k2_pos = m_vel + 0.5*dt_step*m_k1_vel;   m_k2_vel = a_m_pred;
t_k2_pos = t_vel + 0.5*dt_step*t_k1_vel;   t_k2_vel = a_t_2;

% k3
t_vel_k3 = t_vel + 0.5*dt_step*t_k2_vel;
m_pos_k3 = m_pos + 0.5*dt_step*m_k2_pos;
t_pos_k3 = t_pos + 0.5*dt_step*t_k2_pos;

Rtm3 = t_pos_k3 - m_pos_k3;
R3   = norm(Rtm3);
if R3 < 1e-6
    u_los3 = [0;0;0];
else
    u_los3 = Rtm3 / R3;
end


[a_t_3,u_a_t_3, reactive_state,drone_state] = target_maneuver(tnow + 0.5*dt_step,t_vel_k3,target_params_pred,u_a_t_2,reactive_state,R3,u_los3,drone_state);

m_k3_pos = m_vel + 0.5*dt_step*m_k2_vel;   m_k3_vel = a_m_pred;
t_k3_pos = t_vel + 0.5*dt_step*t_k2_vel;   t_k3_vel = a_t_3;

% k4
t_vel_k4 = t_vel + dt_step*t_k3_vel;
m_pos_k4 = m_pos + dt_step*m_k3_pos;
t_pos_k4 = t_pos + dt_step*t_k3_pos;

Rtm4 = t_pos_k4 - m_pos_k4;
R4   = norm(Rtm4);
if R4 < 1e-6
    u_los4 = [0;0;0];
else
    u_los4 = Rtm4 / R4;
end

[a_t_4,u_a_t_4,reactive_state,drone_state] = target_maneuver(tnow + dt_step,t_vel_k4,target_params_pred,u_a_t_3,reactive_state,R4, u_los4,drone_state);

m_k4_pos = m_vel + dt_step*m_k3_vel;       m_k4_vel = a_m_pred;
t_k4_pos = t_vel + dt_step*t_k3_vel;       t_k4_vel = a_t_4;

% Actualización final
m_pos = m_pos + (dt_step/6)*(m_k1_pos+2*m_k2_pos+2*m_k3_pos+m_k4_pos);
m_vel = m_vel + (dt_step/6)*(m_k1_vel+2*m_k2_vel+2*m_k3_vel+m_k4_vel);

t_pos = t_pos + (dt_step/6)*(t_k1_pos+2*t_k2_pos+2*t_k3_pos+t_k4_pos);
t_vel = t_vel + (dt_step/6)*(t_k1_vel+2*t_k2_vel+2*t_k3_vel+t_k4_vel);

% Se devuelve el versor final del subpaso para usarlo como previo en el siguiente
u_a_t_prev = u_a_t_4;




end

% En esta versión de RK4 se sigue propagando el estado completo
% [m_pos,m_vel,t_pos,t_vel], pero con dos matices clave:
%   - El misil se integra con a_m = 0 (esfuerzo nulo dentro del
%     predictor), de forma que solo se actualiza su posición usando
%     la velocidad actual.
%   - La aceleración del blanco a_t NO se congela en todo el paso
%     dt_step, sino que se vuelve a evaluar en cada subetapa de RK4
%     (k1, k2, k3, k4) mediante target_maneuver(t, t_vel, ...).
%
% De esta forma, el esquema mantiene la estructura estándar de RK4
% para sistemas de segundo orden (r_dot = v, v_dot = a), pero la
% maniobra evasiva del target ve una trayectoria de velocidad más
% realista dentro de cada paso de integración. Esto reduce los
% errores de predicción sobre a_t cuando la maniobra cambia de
% forma apreciable dentro de dt_step, sin necesidad de hacer el
% paso del predictor tan pequeño como el de la simulación principal.