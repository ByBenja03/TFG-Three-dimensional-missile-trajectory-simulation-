close all;clear ;

% Fijado el paso global de integración dt, se estudia la influencia del
% parámetro predictive_dt_factor, que controla el paso interno de
% propagación en la ley predictiva. El objetivo es seleccionar un valor que
% reduzca el coste computacional sin degradar apreciablemente la distancia
% de fallo ni introducir comportamientos numéricamente inestables. Por lo
% que primero se studia la estabilidad y leugo se reducen las soluciones
% estables a una que cumpla con los requisitos cpu time y miss.
%Con el dt golbal que se ha fijado suficientemente
% pequeño, el resto de comparativas se realizan con rk4type = FROZEN, ya
% que en estas condiciones el error adicional frente a UPDATED es
% despreciable, con menor coste computacional.


%Para el bloque B0.2 se selecciona un escenario sin interceptación, ya que
%en escenarios con corte por rango mínimo el miss distance estimado queda
%condicionado por el paso temporal dt, en cambio, en un fallo de
%interceptación la distancia mínima obtenida es más representativa de la
%cinemática relativa del encuentro ORDEN DEL BARRIDO: de GRANDE a PEQUEÑO
%(de burdo a preciso).
%factor grande: predictor usa pasos internos grandes → rapido pero
%puede ser impreciso o inestable.
%factor pequeño: predictor usa pasos internos finos  → lento pero
%preciso (referencia).

% MÉTRICAS DE ERROR (misma convencion que B0.1):
%err_rel_vs_anterior:cambio relativo entre factor(i) y factor(i-1).
%Convergencia local. Se calcula dentro del bucle.
%err_rel_vs_referencia : distancia al caso mas preciso (factor minimo,
%ultimo elemento del vector). Se calcula tras el bucle.

%SUBESTUDIO 2 — VERTICAL_S: en bloque 0_2_2
%Se demuestra que la eleccion de factor es robusta tambien para la
%maniobra mas exigente del catalogo (VERTICAL_S, con discontinuidades
%de signo). El barrido se limita a [500 350 200 150 100 75 50] porque
%factores menores tienen coste prohibitivo (~horas) para esta maniobra.
%La referencia para este subestudio es factor=50 (el mas preciso viable).

%Modelo de objetivo que se aleja, es decir, velocidad en eje x>0
%Se emplea error de lanzamiento nulos (en triangulo de colisión
s=struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

%Guiado: se emplea un caso sencillo con TPN para no mezclar este estudio de
%dt factor
guidance_parameters.law_type='PREDICTIVE_GUIDANCE';
guidance_parameters.predictive_variant='VENTANA_CONOCIDA'; %Caso base
guidance_parameters.N_PROGRAMADO=3;
guidance_parameters.tgo_factor_protection=10;
tgo_estimacion.type = 'BASE';

%Objetivo
target_parameters.target_type='STEP';
target_parameters.a_tlatmax_g =6;
target_parameters.t_on=20;
target_parameters.t_off=40;
target_parameters.e_ref=[0;1;0];

%Condicion estandar, con velocidad solo en eje X inicialmente del target
V_T=250;
V_M=300; 
%se empelan estas velocidades para tener un caso cinemático representativo de 
%intercepcion táctica
s.m_pos0 = [0; 0; 0];
s.t_pos0 = [3500; 0; 3500];
u_target_0=[1;0;0];
s.t_vel0 = V_T*u_target_0;


%Se calcula el trianguulo de colision mediante la funcion auxiliar creada
%para ello

s.m_vel0 = triangulo_colision_v_m0(s.t_pos0,s.m_pos0,s.t_vel0,V_M);


%Error inicial
s.m_elevacion_err_deg= 0;
s.m_azimut_err_deg=0;
s.t_elevacion_err_deg= 0;
s.t_azimut_err_deg=0;
s.r_impact_threshold = 5;
s.min_Vc_for_tgo     = 5;


s.Tmax = 240;
s.a_max_g = 10; %en g's
s.use_actuator = 1; 
s.dt=1e-2; 
s.rk4_type = 'UPDATED'; 



s.print_summary = false;
s.guidance_parameters = guidance_parameters;
s.target_parameters = target_parameters;
s.tgo_estimacion = tgo_estimacion;





% Barrido del factor interno del predictor



factor_vec = [0.1 0.5 1 2.5 5 7.5 10 15 20 35 50 100 200 500];

res=struct();
res.factor=factor_vec;
res.miss_distance=nan(size(factor_vec));
res.impact=false(size(factor_vec));
res.impact_time=nan(size(factor_vec));
res.a_max_g=nan(size(factor_vec));
res.J=nan(size(factor_vec));
res.cpu_time=nan(size(factor_vec));
res.has_nan_inf_a_cmd=false(size(factor_vec));
res.has_nan_inf_miss=false(size(factor_vec));
res.max_jump_acmd_g=nan(size(factor_vec));
res.max_jump_a_act_g=nan(size(factor_vec));
res.rel_jump_J_vs_prev_porcent=nan(size(factor_vec));
res.rel_jump_a_act_max_vs_prev_porcent=nan(size(factor_vec));
res.rel_jump_a_cmd_max_vs_prev_porcent=nan(size(factor_vec));
res.err_rel_miss_ref=nan(size(factor_vec));
res.unstable_flag=false(size(factor_vec));

sim_store = cell(size(factor_vec)); %Para guardar las estructuras pues en este caso no solo se guardan variables finales


% Bucle principal

for i=1:numel(factor_vec)
    s_case=s;
    s_case.guidance_parameters.predictive_dt_factor=factor_vec(i);

    tic;
    sim=sim_3d(s_case);
    cpu_now=toc;

    sim_store{i}=sim;
    a_cmd_norm=vecnorm(sim.a_cmd);
    a_act_norm=vecnorm(sim.a_act);
    res.miss_distance(i)=sim.miss_distance;
    res.impact(i)=sim.impact;
    res.impact_time(i)=sim.impact_time;
    res.cpu_time(i)=cpu_now;
    res.a_max_g(i)=max(a_act_norm,[],'omitnan')/9.81;
    res.J(i)=sum(a_act_norm.^2,[],'omitnan')*s_case.dt;
    res.has_nan_inf_a_cmd(i)=any(~isfinite(sim.a_cmd(:)));
    res.has_nan_inf_miss(i)=~isfinite(sim.miss_distance);
    if numel(a_cmd_norm)>=2
        res.max_jump_acmd_g(i)=max(abs(diff(a_cmd_norm)),[],'omitnan')/9.81;
    end
    if numel(a_act_norm)>=2
        res.max_jump_a_act_g(i)=max(abs(diff(a_act_norm)),[],'omitnan')/9.81;
    end
    if i>=2
        res.rel_jump_J_vs_prev_porcent(i)=abs(res.J(i)-res.J(i-1))/max(abs(res.J(i-1)),eps)*100;
        res.rel_jump_a_act_max_vs_prev_porcent(i)=abs(res.a_max_g(i)-res.a_max_g(i-1))/max(abs(res.a_max_g(i-1)),eps)*100;
        res.rel_jump_a_cmd_max_vs_prev_porcent(i)=abs(res.a_max_g(i)-res.a_max_g(i-1))/max(abs(res.a_max_g(i-1)),eps)*100;
    end
end


% Error relativo de miss respecto al factor mas pequeño del barrido

miss_ref=res.miss_distance(1);
for i=1:numel(factor_vec)
    res.err_rel_miss_ref(i)=abs(res.miss_distance(i)-miss_ref)/max(abs(miss_ref),eps);
end

% Flag simple de inestabilidad

for i=1:numel(factor_vec)
    %Se mira si hay NaN o inf
    flag_nan=res.has_nan_inf_a_cmd(i) || res.has_nan_inf_miss(i);
    flag_jump=false;
%Se mira si los saltos son superiores al 20 por ciento en ele sfeurzo J o
%en la aceleracion maxima
    if i>=2
        flag_jump=(res.rel_jump_J_vs_prev_porcent(i)>20) || (res.rel_jump_a_act_max_vs_prev_porcent(i)>20) || (res.rel_jump_a_cmd_max_vs_prev_porcent(i)>20) ;       
                  
    end

    flag_acmd=false;
%Si la aceleración comandada da un salto demasiado grande entre muestras
%consecutivas en relación con su valor máximo,
%más del 50%, se activa señal de inestabilidad
    if isfinite(res.max_jump_acmd_g(i)) && isfinite(res.a_max_g(i))
        flag_acmd=res.max_jump_acmd_g(i)>0.5*max(res.a_max_g(i),eps);
    end
    res.unstable_flag(i)=flag_nan||flag_jump||flag_acmd;
end

% Tabla resumen

T = table( ...
    res.factor(:), ...
    res.miss_distance(:), ...
    res.err_rel_miss_ref(:)*100, ...
    res.cpu_time(:), ...
    res.cpu_time(:)/max(res.cpu_time,[],'omitnan'), ...
    res.a_max_g(:), ...
    res.J(:), ...
    res.max_jump_acmd_g(:), ...
    res.max_jump_a_act_g(:), ...
    res.rel_jump_J_vs_prev_porcent(:), ...
    res.rel_jump_a_act_max_vs_prev_porcent(:), ...
    res.rel_jump_a_cmd_max_vs_prev_porcent(:), ...
    res.has_nan_inf_a_cmd(:), ...
    res.has_nan_inf_miss(:), ...
    res.unstable_flag(:), ...
    'VariableNames', { ...
    'predictive_dt_factor', ...
    'miss_distance_m', ...
    'err_rel_miss_vs_ref_porcent[%]', ...
    'cpu_time_s', ...
    'cpu_time_relativo_respecto_máximo_tanto_por_uno', ...
    'a_max_g', ...
    'J', ...
    'max_jump_acmd_g', ...
    'max_jump_aact_g', ...
    'rel_jump_J_vs_prev_pct', ...
    'rel_jump_a_act_max_vs_prev_porcent[%]', ...
    'rel_jump_a_cmd_max_vs_prev_porcent[%]', ...
    'has_nan_inf_acmd', ...
    'has_nan_inf_miss', ...
    'unstable_flag'});

disp(T)
% Guardado de resultados para si se quiere representar fuera del bloque
save(fullfile('C:\Users\pappb\Desktop\BeniMatLab\RESULTADOS','Bloque0_2_updated_step_resultados.mat'), 'res','sim_store','factor_vec','s','guidance_parameters','target_parameters','tgo_estimacion','T');


% Figura 1: miss distance y cpu_time frente a predictive_dt_factor

figure('Name','B0.2 - miss y cpu time vs predictive dt factor');
yyaxis left
semilogx(factor_vec, res.miss_distance, 'o-','LineWidth',1.4);
ylabel('miss distance [m]');

yyaxis right
semilogx(factor_vec, res.cpu_time, 's-','LineWidth',1.4);
ylabel('cpu time [s]');

grid on;
xlabel('predictive dt factor [-]');
title('Compromiso precision-coste del predictor');
legend('miss distance','cpu time','Location','best');


% Figura 2: error relativo de miss respecto a la referencia mas fina

figure('Name','B0.2 - error relativo de miss respecto a referencia');
semilogx(factor_vec, res.err_rel_miss_ref*100, 'd-','LineWidth',1.4);
grid on;
xlabel('predictive dt factor [-]');
ylabel('error relativo en miss respecto al factor minimo [%]');
title('Error relativo de miss frente a la referencia');


% Figura 3: cpu_time vs error relativo de miss
% Punto deseable: abajo a la izquierda

figure('Name','B0.2 - CPU time respecto cpu time máximo vs error relativo de miss');
plot(res.cpu_time/max(res.cpu_time,[],'omitnan'), res.err_rel_miss_ref*100, 'o','MarkerSize',7,'LineWidth',1.4);
grid on;
xlabel('cpu time relativo en tanto por uno respecto al tiempo máximo');
ylabel('error relativo en miss respecto al factor minimo [%]');
title('Compromiso coste-precision');
text(res.cpu_time, res.err_rel_miss_ref*100, string(factor_vec), ...
    'VerticalAlignment','bottom','HorizontalAlignment','left');


% Figura 4: a_max y J frente al factor

figure('Name','B0.2 - amax y J');
subplot(2,1,1)
semilogx(factor_vec, res.a_max_g, 'o-','LineWidth',1.4);
grid on;
xlabel('predictive dt factor [-]');
ylabel('a_{max} [g]');
title('Pico de aceleracion aplicada');

subplot(2,1,2)
semilogx(factor_vec, res.J, 's-','LineWidth',1.4);
grid on;
xlabel('predictive dt factor [-]');
ylabel('J');
title('Esfuerzo acumulado de control');


% Figura 5: saltos en a_act_max, a_cmd_max y J entre factores consecutivos

figure('Name','B0.2 - saltos relativos entre factores consecutivos');
subplot(3,1,1)
semilogx(factor_vec, res.rel_jump_a_act_max_vs_prev_porcent, 'o-','LineWidth',1.4);
grid on;
xlabel('predictive dt factor [-]');
ylabel('\Delta a_{max} relativo [%]');
title('Salto relativo de a_{act-max} entre factores consecutivos');

subplot(3,1,2)
semilogx(factor_vec, res.rel_jump_a_cmd_max_vs_prev_porcent, 'o-','LineWidth',1.4);
grid on;
xlabel('predictive dt factor [-]');
ylabel('\Delta a_{max} relativo [%]');
title('Salto relativo de a_{cmd-max} entre factores consecutivos');

subplot(3,1,3)
semilogx(factor_vec, res.rel_jump_J_vs_prev_porcent, 's-','LineWidth',1.4);
grid on;
xlabel('predictive dt factor [-]');
ylabel('\Delta J relativo [%]');
title('Salto relativo de J entre factores consecutivos');


% Figura 6: aceleraciones comandadas para inspeccion visual de inestabilidades
% Se representan todos los casos en la misma figura

figure('Name','B0.2 - aceleracion comandada para todos los factores');
hold on;
for i = 1:numel(factor_vec)
    sim = sim_store{i};
    plot(sim.t_step, vecnorm(sim.a_cmd,2,1)/9.81, 'LineWidth',1.0, ...
        'DisplayName', sprintf('factor=%g',factor_vec(i)));
end
grid on;
xlabel('time [s]');
ylabel('||a_{cmd}|| [g]');
title('Aceleracion comandada del misil');
legend('Location','eastoutside');


% Figura 7: aceleracion aplicada para todos los factores

figure('Name','B0.2 - aceleracion aplicada para todos los factores');
hold on;
for i = 1:numel(factor_vec)
    sim = sim_store{i};
    plot(sim.t_step, vecnorm(sim.a_act,2,1)/9.81, 'LineWidth',1.0, ...
        'DisplayName', sprintf('factor=%g',factor_vec(i)));
end
grid on;
xlabel('time [s]');
ylabel('||a_{act}|| [g]');
title('Aceleracion aplicada del misil');
legend('Location','eastoutside');