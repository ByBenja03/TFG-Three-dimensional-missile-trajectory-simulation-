function v_misil_0 =triangulo_colision_v_m0(t_pos0, m_pos0, t_vel0, VM)

R0=t_pos0-m_pos0;
a=dot(t_vel0,t_vel0)-VM^2;
b=2*dot(R0,t_vel0);
c=dot(R0,R0);

troots=roots([a b c]);
troots=troots(abs(imag(troots))<1e-9); %Soluciones reales
troots=real(troots); 
troots=troots(troots>0); %Soluciones mayores que 0 pues es un tiempo hasta intercepción

if isempty(troots)
    warning('No hay solución lead positiva. Se usa persecución directa inicial.');
    u_m_0=R0/norm(R0);
else
    tlead=min(troots); %se elige el menor de los posibles valores
    r_intercept=t_pos0+t_vel0*tlead;
    u_m_0=r_intercept-m_pos0;
    u_m_0=u_m_0/norm(u_m_0);
end

v_misil_0=VM*u_m_0;
end
