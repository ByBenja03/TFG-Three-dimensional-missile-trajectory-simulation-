close all;clear ;

%Para el bloque B0.3 se selecciona un escenario sin interceptación, asi
%la distancia mínima obtenida es más representativa de la cinemática
%relativa del encuentro. Se emplean los valores de dt y dtfactor
%seleccionados en B0.1 y B0.2.
%Se demostrará primero el efecto de usar un tgo mejorado, y luego
%escenarios en los cuales pueden sufrir oscilaciones numericas debido a las
%variaciones del discriminante del 'MEJORADO'. Se miran miss y tgo.
%Modelo de objetivo que se aleja, es decir, velocidad en eje x>0.
%Se emplea error de lanzamiento nulos (en triangulo de colisión).
%Para este estudio se emplea guidance_law de forma que si tgo es NaN
%tambien corta PPN, para demostrar el porque PPN no se cortará por ello.


s=struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

%Se fijan los parametros comunes del guiado.
guidance_parameters.N_PROGRAMADO=3;
guidance_parameters.tgo_factor_protection=10;

%Se define una maniobra sencilla del objetivo para la comparacion base.
target_parameters.target_type='REACTIVE';
target_parameters.a_tlatmax_g=6;
target_parameters.t_on=5;
target_parameters.t_off=40;
target_parameters.e_ref=[0;1;0];

target_parameters.reactive_type='BREAK_TURN'; %['STEP_REACTIVE' 'BARREL_ROLL_REACTIVE' 'BREAK_TURN' 'DRONE_REACTIVE_REVERSION']
target_parameters.reactive.r_trigger   = 2000;
target_parameters.reactive.r_release   = 2500;%Si no lo pongo solo se sale por time
target_parameters.reactive.t_active_min = 2.0; %Segundos
target_parameters.reactive.t_active_max = Inf;
target_parameters.reactive.only_once    = true;
target_parameters.break_turn_mode='OUT_OF_PLANE';

%Se fija la geometria inicial del encuentro.
s.m_pos0=[0;0;0];
s.t_pos0=[3500;0;3500];
u_target_0=[1;0;0];

%Caso nominal de velocidades para la comparacion principal.
V_T_nom=250;
V_M_nom=300;
s.t_vel0=V_T_nom*u_target_0;
s.m_vel0=triangulo_colision_v_m0(s.t_pos0,s.m_pos0,s.t_vel0,V_M_nom);

%No se mete error inicial para aislar el efecto del estimador de tgo.
s.m_elevacion_err_deg=0;
s.m_azimut_err_deg=0;
s.t_elevacion_err_deg=0;
s.t_azimut_err_deg=0;

%Se fijan umbrales y limites generales de la simulacion.
s.r_impact_threshold=5;
s.min_Vc_for_tgo=5;
s.Tmax=240;
s.a_max_g=10;
s.use_actuator=1;
s.print_summary=false;

%Aqui se usa un unico dt y un unico esquema RK4 para no mezclar efectos.
s.dt=0.01;
s.rk4_type='UPDATED';
guidance_parameters.predictive_variant='VENTANA_CONOCIDA';
guidance_parameters.predictive_dt_factor=15;
%Se guardan dentro del escenario los bloques de parametros.
s.guidance_parameters=guidance_parameters;
s.target_parameters=target_parameters;
s.tgo_estimacion=tgo_estimacion;

%Listas de casos que se quieren comparar.
law_list={'PREDICTIVE_GUIDANCE'};
estimador_list={'BASE','MEJORADO'};

% SIMULACIONES NOMINALES

%Aqui se iran guardando todos los resultados del bloque.
resultados_bloque_03=struct();

for ilaw=1:numel(law_list)

law_now=law_list{ilaw};
resultados_bloque_03.(law_now)=struct();

for iest=1:numel(estimador_list)

estimador_now=estimador_list{iest};

%En cada iteracion se parte del mismo caso base y solo se cambia
%la ley de guiado o el estimador de tgo.
s_case=s;
s_case.guidance_parameters.law_type=law_now;
s_case.tgo_estimacion.type=estimador_now;

%Se ejecuta la simulacion completa del encuentro.
tic;
sim=sim_3d(s_case);
cpu_now=toc;

%Se sacan modulos de aceleracion para resumir despues el esfuerzo.
a_act_norm=vecnorm(sim.a_act);
a_cmd_norm=vecnorm(sim.a_cmd);

%Se guarda todo de forma compacta para poder representar luego.
res_case=struct();
res_case.law_type=law_now;
res_case.estimador=estimador_now;
res_case.dt=s_case.dt;
res_case.rk4_type=s_case.rk4_type;
res_case.sim=sim;
res_case.miss_distance=sim.miss_distance;
res_case.impact=sim.impact;
res_case.impact_time=sim.impact_time;
res_case.t=sim.t_step;
res_case.tgo=sim.tgo;
res_case.range=sim.range;
res_case.Vc=sim.Vc;
res_case.a_cmd_norm=a_cmd_norm;
res_case.a_act_norm=a_act_norm;
res_case.a_max_g=max(a_act_norm,[],'omitnan')/9.81;
res_case.J=sum(a_act_norm.^2,[],'omitnan')*s_case.dt;
res_case.cpu_time=cpu_now;

resultados_bloque_03.(law_now).(estimador_now)=res_case;

end
end

% DIFERENCIAS RELATIVAS NOMINALES RESPECTO A BASE

%En esta parte se compara BASE frente a MEJORADO usando BASE como
%referencia, tanto para tgo en el tiempo como para miss distance final.
for ilaw=1:numel(law_list)

law_now=law_list{ilaw};
base_case=resultados_bloque_03.(law_now).BASE;
mej_case=resultados_bloque_03.(law_now).MEJORADO;

%Se toma la malla temporal del caso BASE como referencia comun.
t_base=base_case.sim.t_step(:);
t_mej=mej_case.sim.t_step(:);
t_common=t_base;
tgo_base=base_case.sim.tgo(:);

%Se interpola el caso mejorado para poder comparar instante a instante.
tgo_mej_interp=interp1(t_mej,mej_case.sim.tgo(:),t_common,'linear',NaN);

%Error relativo en porcentaje respecto a BASE.
err_rel_tgo_pct=100*(tgo_mej_interp-tgo_base)./max(abs(tgo_base),eps);

resultados_bloque_03.(law_now).comparacion=struct();
resultados_bloque_03.(law_now).comparacion.t_common=t_common;
resultados_bloque_03.(law_now).comparacion.tgo_base=tgo_base;
resultados_bloque_03.(law_now).comparacion.tgo_mejorado_interp=tgo_mej_interp;
resultados_bloque_03.(law_now).comparacion.err_rel_tgo_pct=err_rel_tgo_pct;
resultados_bloque_03.(law_now).comparacion.err_rel_miss_pct=...
100*(mej_case.miss_distance-base_case.miss_distance)/max(abs(base_case.miss_distance),eps);

end

% TABLA RESUMEN NOMINAL

%Se prepara una tabla sencilla para revisar rapido los resultados base.
law_col={};
estimador_col={};
impact_col=false(0,1);
impact_time_col=nan(0,1);
miss_col=nan(0,1);
amax_col=nan(0,1);
J_col=nan(0,1);
cpu_col=nan(0,1);

for ilaw=1:numel(law_list)
law_now=law_list{ilaw};

for iest=1:numel(estimador_list)
estimador_now=estimador_list{iest};
r=resultados_bloque_03.(law_now).(estimador_now);

law_col{end+1,1}=law_now;
estimador_col{end+1,1}=estimador_now;
impact_col(end+1,1)=r.impact;
impact_time_col(end+1,1)=r.impact_time;
miss_col(end+1,1)=r.miss_distance;
amax_col(end+1,1)=r.a_max_g;
J_col(end+1,1)=r.J;
cpu_col(end+1,1)=r.cpu_time;

end
end

T_nominal=table(law_col,estimador_col,impact_col,impact_time_col,miss_col,amax_col,J_col,cpu_col,...
'VariableNames',{'law_type','estimador','impact','impact_time_s','miss_distance_m','a_max_g','J','cpu_time_s'});

disp(T_nominal)

% =========================================================================
% VISUALIZACION (2 figuras)
% =========================================================================

% ---- FIGURA 1: comparacion de tgo entre estimadores BASE y MEJORADO ----
% Una fila de subplots por cada ley de guiado en law_list (con la lista
% actual, una unica fila): a la izquierda evolucion temporal de tgo para
% BASE y MEJORADO superpuestos, a la derecha la diferencia relativa entre
% ambos (MEJORADO respecto a BASE).
n_law=numel(law_list);
figure('Name','B0.3 - comparacion de tgo entre estimadores BASE y MEJORADO');

for ilaw=1:n_law
    law_now=law_list{ilaw};
    base_case=resultados_bloque_03.(law_now).BASE;
    mej_case=resultados_bloque_03.(law_now).MEJORADO;
    comp=resultados_bloque_03.(law_now).comparacion;

    subplot(n_law,2,2*ilaw-1);
    plot(base_case.sim.t_step,base_case.sim.tgo,'LineWidth',1.4); hold on;
    plot(mej_case.sim.t_step,mej_case.sim.tgo,'LineWidth',1.4);
    grid on;
    xlabel('t [s]');
    ylabel('t_{go} estimado [s]');
    legend('BASE','MEJORADO','Location','best');
    title(sprintf('%s: evolucion temporal de t_{go}',law_now),'Interpreter','none');

    subplot(n_law,2,2*ilaw);
    plot(comp.t_common,comp.err_rel_tgo_pct,'LineWidth',1.4);
    grid on;
    xlabel('t [s]');
    ylabel('error relativo t_{go} [%]');
    title(sprintf('%s: diferencia relativa de t_{go} (MEJORADO vs BASE)',law_now),'Interpreter','none');
end

% ---- FIGURA 2: miss distance y coste computacional por caso ----
% Se reutilizan las columnas ya construidas para T_nominal (law_col,
% estimador_col, miss_col, cpu_col) para no repetir el bucle.
casos_label=strcat(law_col,{' - '},estimador_col);

figure('Name','B0.3 - miss distance y coste computacional por caso');

subplot(1,2,1);
bar(miss_col);
grid on;
set(gca,'XTickLabel',casos_label);
xtickangle(20);
ylabel('miss distance [m]');
title('Miss distance por caso');

subplot(1,2,2);
bar(cpu_col);
grid on;
set(gca,'XTickLabel',casos_label);
xtickangle(20);
ylabel('tiempo de CPU [s]');
title('Coste computacional por caso');