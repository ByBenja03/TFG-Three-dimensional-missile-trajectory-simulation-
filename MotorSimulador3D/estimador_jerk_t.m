function jerk_t = estimador_jerk_t(a_t_hist, indice_bucle, dt)
k = indice_bucle;
if k == 1
    jerk_t = [0; 0; 0];
elseif k == 2
    % 1ª derivada, orden 1
    jerk_t = (a_t_hist(:,k) - a_t_hist(:,k-1)) / dt;
else
    % 1ª derivada, orden 2 (3 pt backward)
    jerk_t = (3*a_t_hist(:,k) - 4*a_t_hist(:,k-1) + a_t_hist(:,k-2)) / (2*dt);
end
end


%{
1º Opcion: mediante diferencias finitas al tener datos ideales es lo más sencillo
, 2º opcion kalman 3 fading memory
(más para enlazar con datos ruidosos para siguiente paso)
 Se usa un backward de segundo orden : justificacion en carpeta TFG en PDF!!!!

Siguiendo la terminología de Zarchan, se adopta un modelo de guiado de 
zero‑lag guidance system, en el que los bloques de seeker, filtro, guidance 
y autopiloto se consideran ideales y sin dinámica interna, de forma que no 
introducen retardo apreciable entre medida y mando.


Bajo esta hipótesis de zero‑lag guidance, la estimación del jerk 
debe ser causal y sin retardo, lo que motiva el uso de un esquema backward 
en lugar de centrado para la derivada numérica.
%}

%Si nos encontramos en iteración k=1 entonces se asume que la sobreaceleración
%del target es 0. En k=2 se
%emplea una aproximación de priemr orden, mientras que a partir de ahí, de
%tercer orden.2 orden (3 puntos) (3f(k)-4f(k-1)+f(k-2))/2h + error
%Primer orden (dos puntos) (f(k)-f(k-1))/h + error


%Incluir análisis de la variacion del error con dt, de esquema tipo
%PruebaDIferenciacionNumerica