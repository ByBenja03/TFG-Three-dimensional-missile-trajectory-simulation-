function [m_pos,m_vel,t_pos,t_vel] = rk4_step(m_pos,m_vel,a_m,t_pos,t_vel,a_t,dt)
%Frozen aceleration: como dt<<tgo tratamos a la aceleración como constante:
%variable sería llamar a calcular en cada paso neuvo la nueva aceleración.
m_k1_pos = m_vel;  m_k1_vel = a_m;
t_k1_pos = t_vel;  t_k1_vel = a_t;

m_k2_pos = m_vel + 0.5*dt*m_k1_vel; m_k2_vel = a_m;
t_k2_pos = t_vel + 0.5*dt*t_k1_vel; t_k2_vel = a_t;

m_k3_pos = m_vel + 0.5*dt*m_k2_vel; m_k3_vel = a_m;
t_k3_pos = t_vel + 0.5*dt*t_k2_vel; t_k3_vel = a_t;

m_k4_pos = m_vel + dt*m_k3_vel;     m_k4_vel = a_m;
t_k4_pos = t_vel + dt*t_k3_vel;     t_k4_vel = a_t;

m_pos = m_pos + (dt/6)*(m_k1_pos+2*m_k2_pos+2*m_k3_pos+m_k4_pos);
m_vel = m_vel + (dt/6)*(m_k1_vel+2*m_k2_vel+2*m_k3_vel+m_k4_vel);
t_pos = t_pos + (dt/6)*(t_k1_pos+2*t_k2_pos+2*t_k3_pos+t_k4_pos);
t_vel = t_vel + (dt/6)*(t_k1_vel+2*t_k2_vel+2*t_k3_vel+t_k4_vel);
end
