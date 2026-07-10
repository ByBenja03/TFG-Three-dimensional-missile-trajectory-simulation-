function [m_pos,m_vel,t_pos,t_vel] = rk4_step_update(m_pos,m_vel,a_m_1,t_pos,t_vel,a_t_1,dt,target_params,u_a_t_prev,tnow,reactive_state,drone_state,guidance_parameters,minVc,tgo_estimacion,use_act,a_max,jerk_t)

%Como jerk solo se usa para weave guidance y por tanto solo target con
%weave, se deja congelado , dado que solo
% se usa en la ley WEAVE (maniobra sinusoidal suave) y que dt es muy pequeño,
% la variacion real del jerk dentro de un paso es despreciable frente a otros
% errores de modelado y de integracion.

%k1

m_k1_pos = m_vel;  m_k1_vel = a_m_1;
t_k1_pos = t_vel;  t_k1_vel = a_t_1;

%k2
t_vel_k2 = t_vel + 0.5*dt*t_k1_vel;
m_vel_k2= m_vel+0.5*dt*m_k1_vel;
m_pos_k2 = m_pos + 0.5*dt*m_k1_pos;
t_pos_k2 = t_pos + 0.5*dt*t_k1_pos;

%Bloque similar a sim_3d para k2
Rtm2 = t_pos_k2 - m_pos_k2;
Vtm2=t_vel_k2-m_vel_k2;
R2   = norm(Rtm2);
if R2 < 1e-9
    m_pos=m_vel_k2;
    t_pos=t_pos_k2;
    return
else
    u_los2 = Rtm2 / R2;
end
Vc2=-dot(Rtm2,Vtm2)/R2;
u_los_rate2=cross(Rtm2,Vtm2)/R2^2;

tgo2=estimador_tgo(Vc2,minVc,R2,tgo_estimacion,a_m_1,u_los2);



[a_t_2,u_a_t_2,reactive_state_now,drone_state_now] = target_maneuver(tnow + 0.5*dt,t_vel_k2,target_params,u_a_t_prev,reactive_state,R2,u_los2,drone_state);
[a_c_2,~,~,~,~]= guidance_law(guidance_parameters,u_los2,Vc2,u_los_rate2,m_vel_k2, Rtm2, Vtm2, tgo2, a_t_2, dt,target_params, jerk_t, tnow+0.5*dt, m_pos_k2, t_pos_k2, t_vel_k2, u_a_t_prev, reactive_state, drone_state );
if use_act 

    nrm_2 = norm(a_c_2);
    if nrm_2>a_max
        a_m_2=a_c_2*(a_max/nrm_2);
    else
        a_m_2=a_c_2;
    end
else
    
    a_m_2=a_c_2;
end

reactive_state=reactive_state_now;
drone_state=drone_state_now;




m_k2_pos = m_vel_k2;   m_k2_vel = a_m_2;
t_k2_pos = t_vel_k2;   t_k2_vel = a_t_2;

% k3
t_vel_k3 = t_vel + 0.5*dt*t_k2_vel;
m_vel_k3= m_vel + 0.5*dt*m_k2_vel;
m_pos_k3 = m_pos + 0.5*dt*m_k2_pos;
t_pos_k3 = t_pos + 0.5*dt*t_k2_pos;

Rtm3 = t_pos_k3 - m_pos_k3;
Vtm3=t_vel_k3-m_vel_k3;
R3   = norm(Rtm3);
if R3 < 1e-9
    m_pos=m_vel_k3;
    t_pos=t_pos_k3;
    return
else
    u_los3 = Rtm3 / R3;
end
Vc3=-dot(Rtm3,Vtm3)/R3;
u_los_rate3=cross(Rtm3,Vtm3)/R3^2;

tgo3=estimador_tgo(Vc3,minVc,R3,tgo_estimacion,a_m_2,u_los3);



[a_t_3,u_a_t_3, reactive_state_now,drone_state_now] = target_maneuver(tnow + 0.5*dt,t_vel_k3,target_params,u_a_t_2,reactive_state,R3,u_los3,drone_state);
[a_c_3,~,~,~,~]= guidance_law(guidance_parameters,u_los3,Vc3,u_los_rate3,m_vel_k3, Rtm3, Vtm3, tgo3, a_t_3, dt,target_params, jerk_t, tnow+0.5*dt, m_pos_k3, t_pos_k3, t_vel_k3, u_a_t_2, reactive_state, drone_state );
if use_act 

    nrm_3 = norm(a_c_3);
    if nrm_3>a_max
        a_m_3=a_c_3*(a_max/nrm_3);
    else
        a_m_3=a_c_3;
    end
else
    
    a_m_3=a_c_3;
end

reactive_state=reactive_state_now;
drone_state=drone_state_now;



m_k3_pos = m_vel_k3;   m_k3_vel = a_m_3;
t_k3_pos = t_vel_k3;   t_k3_vel = a_t_3;

% k4
t_vel_k4 = t_vel + dt*t_k3_vel;
m_vel_k4= m_vel+ dt*m_k3_vel;
m_pos_k4 = m_pos + dt*m_k3_pos;
t_pos_k4 = t_pos + dt*t_k3_pos;

Rtm4 = t_pos_k4 - m_pos_k4;
Vtm4= t_vel_k4-m_vel_k4;
R4   = norm(Rtm4);
if R4 < 1e-9
    m_pos=m_vel_k4;
    t_pos=t_pos_k4;
    return
else
    u_los4 = Rtm4 / R4;
end
Vc4=-dot(Rtm4,Vtm4)/R4;
u_los_rate4=cross(Rtm4,Vtm4)/R4^2;

tgo4=estimador_tgo(Vc4,minVc,R4,tgo_estimacion,a_m_3,u_los4);

[a_t_4,~,~,~] = target_maneuver(tnow + dt,t_vel_k4,target_params,u_a_t_3,reactive_state,R4, u_los4,drone_state);

[a_c_4,~,~,~,~]= guidance_law(guidance_parameters,u_los4,Vc4,u_los_rate4,m_vel_k4, Rtm4, Vtm4, tgo4, a_t_4, dt,target_params, jerk_t, tnow+dt, m_pos_k4, t_pos_k4, t_vel_k4, u_a_t_3, reactive_state, drone_state );
if use_act 

    nrm_4 = norm(a_c_4);
    if nrm_4>a_max
        a_m_4=a_c_4*(a_max/nrm_4);
    else
        a_m_4=a_c_4;
    end
else
    
    a_m_4=a_c_4;
end




m_k4_pos = m_vel_k4;       m_k4_vel = a_m_4;
t_k4_pos = t_vel_k4;       t_k4_vel = a_t_4;

% Actualización final
m_pos = m_pos + (dt/6)*(m_k1_pos+2*m_k2_pos+2*m_k3_pos+m_k4_pos);
m_vel = m_vel + (dt/6)*(m_k1_vel+2*m_k2_vel+2*m_k3_vel+m_k4_vel);

t_pos = t_pos + (dt/6)*(t_k1_pos+2*t_k2_pos+2*t_k3_pos+t_k4_pos);
t_vel = t_vel + (dt/6)*(t_k1_vel+2*t_k2_vel+2*t_k3_vel+t_k4_vel);

% Se devuelve el versor final del subpaso para usarlo como previo en el siguiente


end
