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

% CONFIGURACION BASE ANTES DE LANZAR CAMBIAR GUIDACNE LAWW!!!!!!!!
warning('cambiar guidance_law')
%Se crean las estructuras principales del escenario.
s=struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

%Se fijan los parametros comunes del guiado.
guidance_parameters.N_PROGRAMADO=3;
guidance_parameters.tgo_factor_protection=10;

%Se define una maniobra sencilla del objetivo para la comparacion base.
target_parameters.target_type='STEP';
target_parameters.a_tlatmax_g=6;
target_parameters.t_on=5;
target_parameters.t_off=40;
target_parameters.e_ref=[0;1;0];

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
s.dt=0.001;
s.rk4_type='FROZEN';

%Se guardan dentro del escenario los bloques de parametros.
s.guidance_parameters=guidance_parameters;
s.target_parameters=target_parameters;
s.tgo_estimacion=tgo_estimacion;

%Listas de casos que se quieren comparar.
law_list={'TPN','PPN'};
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

% VISUALIZACION NOMINAL

%Miss distance final en una sola figura con barras agrupadas.
figure('Name','B0.3 - miss distance por ley y estimador');
y_miss=[
resultados_bloque_03.TPN.BASE.miss_distance resultados_bloque_03.TPN.MEJORADO.miss_distance;
resultados_bloque_03.PPN.BASE.miss_distance resultados_bloque_03.PPN.MEJORADO.miss_distance];
bar(y_miss)
grid on;
set(gca,'XTickLabel',{'TPN','PPN'});
xlabel('Ley de guiado');
ylabel('miss distance [m]');
legend('BASE','MEJORADO','Location','best');
title('Comparacion de miss distance');

%Diferencia relativa de miss distance, siempre respecto a BASE.
figure('Name','B0.3 - error relativo miss distance');
y_err_miss=[
resultados_bloque_03.TPN.comparacion.err_rel_miss_pct,...
resultados_bloque_03.PPN.comparacion.err_rel_miss_pct];
bar(y_err_miss)
grid on;
set(gca,'XTickLabel',{'TPN','PPN'});
xlabel('Ley de guiado');
ylabel('error relativo miss distance [%]');
title('Diferencia relativa de miss distance de MEJORADO respecto a BASE');

%Comparacion temporal de tgo para TPN.
figure('Name','B0.3 - tgo temporal TPN');
plot(resultados_bloque_03.TPN.BASE.sim.t_step,resultados_bloque_03.TPN.BASE.sim.tgo,'LineWidth',1.4);hold on;
plot(resultados_bloque_03.TPN.MEJORADO.sim.t_step,resultados_bloque_03.TPN.MEJORADO.sim.tgo,'LineWidth',1.4);
grid on;
xlabel('t [s]');
ylabel('tgo estimado [s]');
legend('BASE','MEJORADO','Location','best');
title('TPN - evolucion temporal de tgo');

%Error relativo temporal de tgo para TPN respecto a BASE.
figure('Name','B0.3 - error relativo tgo TPN');
plot(resultados_bloque_03.TPN.comparacion.t_common,...
resultados_bloque_03.TPN.comparacion.err_rel_tgo_pct,'LineWidth',1.4);
grid on;
xlabel('t [s]');
ylabel('error relativo tgo [%]');
title('TPN - diferencia relativa de tgo de MEJORADO respecto a BASE');

%Comparacion temporal de tgo para PPN.
figure('Name','B0.3 - tgo temporal PPN');
plot(resultados_bloque_03.PPN.BASE.sim.t_step,resultados_bloque_03.PPN.BASE.sim.tgo,'LineWidth',1.4);hold on;
plot(resultados_bloque_03.PPN.MEJORADO.sim.t_step,resultados_bloque_03.PPN.MEJORADO.sim.tgo,'LineWidth',1.4);
grid on;
xlabel('t [s]');
ylabel('tgo estimado [s]');
legend('BASE','MEJORADO','Location','best');
title('PPN - evolucion temporal de tgo');

%Error relativo temporal de tgo para PPN respecto a BASE.
figure('Name','B0.3 - error relativo tgo PPN');
plot(resultados_bloque_03.PPN.comparacion.t_common,...
resultados_bloque_03.PPN.comparacion.err_rel_tgo_pct,'LineWidth',1.4);
grid on;
xlabel('t [s]');
ylabel('error relativo tgo [%]');
title('PPN - diferencia relativa de tgo de MEJORADO respecto a BASE');

% ESTUDIO DE INESTABILIDADES

%En esta parte se fuerza un caso en el que vT es cercana o mayor que vM,
%porque ahi puede dejar de ser valido el lead inicial.
s_inest=s;

V_T_inest=300;
V_M_inest=300;

s_inest.t_vel0=V_T_inest*u_target_0;

%Se usa la version etiquetada del triangulo de colision para saber
%si el lead inicial es valido o si se cae en persecucion directa.
[v_m0_inest,lead_valido_inest,tlead_inest,modo_inicial_inest]=...
triangulo_colision_v_m0_etiquetado_validez_lead(s_inest.t_pos0,s_inest.m_pos0,s_inest.t_vel0,V_M_inest,false);

s_inest.m_vel0=v_m0_inest;

%Se guarda tambien la informacion inicial del caso inestable.
resultados_inestabilidad=struct();
resultados_inestabilidad.condicion_inicial=struct();
resultados_inestabilidad.condicion_inicial.V_T=V_T_inest;
resultados_inestabilidad.condicion_inicial.V_M=V_M_inest;
resultados_inestabilidad.condicion_inicial.speed_ratio=V_T_inest/V_M_inest;
resultados_inestabilidad.condicion_inicial.lead_valido=lead_valido_inest;
resultados_inestabilidad.condicion_inicial.tlead=tlead_inest;
resultados_inestabilidad.condicion_inicial.modo_inicial=modo_inicial_inest;

for ilaw=1:numel(law_list)

law_now=law_list{ilaw};

%Aqui solo se usa el estimador mejorado, como se habia fijado.
s_case=s_inest;
s_case.guidance_parameters.law_type=law_now;
s_case.tgo_estimacion.type='MEJORADO';

%Se simulan ambos guiados para ver si aparecen oscilaciones.
tic;
sim=sim_3d(s_case);
cpu_now=toc;

a_cmd_norm=vecnorm(sim.a_cmd);
a_act_norm=vecnorm(sim.a_act);

%Se guardan las magnitudes principales del caso inestable.
res_case=struct();
res_case.law_type=law_now;
res_case.estimador='MEJORADO';
res_case.sim=sim;
res_case.miss_distance=sim.miss_distance;
res_case.impact=sim.impact;
res_case.impact_time=sim.impact_time;
res_case.a_cmd_norm=a_cmd_norm;
res_case.a_act_norm=a_act_norm;
res_case.a_max_g=max(a_act_norm,[],'omitnan')/9.81;
res_case.J=sum(a_act_norm.^2,[],'omitnan')*s_case.dt;
res_case.cpu_time=cpu_now;

resultados_inestabilidad.(law_now)=res_case;

end

% TABLA RESUMEN INESTABILIDADES

%Se resume tambien el caso de inestabilidad en una tabla corta.
T_inest=table(...
{resultados_inestabilidad.TPN.law_type;resultados_inestabilidad.PPN.law_type},...
[resultados_inestabilidad.TPN.impact;resultados_inestabilidad.PPN.impact],...
[resultados_inestabilidad.TPN.impact_time;resultados_inestabilidad.PPN.impact_time],...
[resultados_inestabilidad.TPN.miss_distance;resultados_inestabilidad.PPN.miss_distance],...
[resultados_inestabilidad.TPN.a_max_g;resultados_inestabilidad.PPN.a_max_g],...
[resultados_inestabilidad.TPN.J;resultados_inestabilidad.PPN.J],...
'VariableNames',{'law_type','impact','impact_time_s','miss_distance_m','a_max_g','J'});

disp(T_inest)

% VISUALIZACION INESTABILIDADES

%Se representa la aceleracion comandada de ambos guiados en la misma
%figura para ver si aparece oscilacion o comportamiento irregular.
% VISUALIZACION INESTABILIDADES

% figure('Name','B0.3 - inestabilidades a_cmd');
% subplot(2,1,1)
% plot(resultados_inestabilidad.TPN.sim.t_step,...
% resultados_inestabilidad.TPN.a_cmd_norm/9.81,'LineWidth',1.4)
% grid on;
% xlabel('t [s]');
% ylabel('|a_{cmd}| [g]');
% legend('TPN','Location','best');
% 
% subplot(2,1,2)
% plot(resultados_inestabilidad.PPN.sim.t_step,...
% resultados_inestabilidad.PPN.a_cmd_norm/9.81,'Color',[1 0.5 0],'LineWidth',1.4);
% grid on;
% xlabel('t [s]');
% ylabel('|a_{cmd}| [g]');
% legend('PPN','Location','best');
% 
% 
% 
% %Se representa la aceleracion actuada para ver el efecto real del actuador.
% figure('Name','B0.3 - inestabilidades a_act');
% subplot(2,1,1)
% plot(resultados_inestabilidad.TPN.sim.t_step,...
% resultados_inestabilidad.TPN.a_act_norm/9.81,'LineWidth',1.4);
% grid on;
% xlabel('t [s]');
% xlim([0 25])
% ylabel('|a_{act}| [g]');
% legend('TPN','Location','best');
% 
% subplot(2,1,2)
% plot(resultados_inestabilidad.PPN.sim.t_step,...
% resultados_inestabilidad.PPN.a_act_norm/9.81,'Color',[1 0.5 0],'LineWidth',1.4);
% grid on;
% xlabel('t [s]');
% xlim([0 25])
% ylabel('|a_{act}| [g]');
% legend('PPN','Location','best');
% 
% 
% 
% %Se representa tgo para ver como evoluciona en el caso inestable.
% figure('Name','B0.3 - inestabilidades tgo');
% plot(resultados_inestabilidad.TPN.sim.t_step,...
% resultados_inestabilidad.TPN.sim.tgo,'LineWidth',1.4);hold on;
% plot(resultados_inestabilidad.PPN.sim.t_step,...
% resultados_inestabilidad.PPN.sim.tgo,'LineWidth',1.4);
% grid on;
% xlabel('t [s]');
% ylabel('tgo estimado [s]');
% legend('TPN','PPN','Location','best');
% title('Estudio de inestabilidades - evolucion temporal de tgo');

% ESTRUCTURAS FINALES

%Se compacta todo en una sola estructura 
bloque_03=struct();
bloque_03.configuracion_nominal=s;
bloque_03.resultados_nominales=resultados_bloque_03;
bloque_03.tabla_nominal=T_nominal;
bloque_03.configuracion_inestabilidad=s_inest;
bloque_03.resultados_inestabilidad=resultados_inestabilidad;
bloque_03.tabla_inestabilidad=T_inest;
save(fullfile('C:\Users\pappb\Desktop\BeniMatLab\RESULTADOS','B03_efecto_tgo'),'bloque_03')