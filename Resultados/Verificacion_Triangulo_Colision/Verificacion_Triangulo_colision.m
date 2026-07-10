close all;clear ;
%Escenario que se configura con aceleracion del misil y target nulos,
%verificando la colision con cero error inicial
s = struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

s.dt = 0.01; s.Tmax = 240;
s.a_max_g = 10; s.use_actuator = 1; 
s.rk4_type='UPDATED'; 



V_T=210;
s.m_pos0 = [0; 0; 0];
s.t_pos0 = [4000; 0; 2000];
[~,u_target_0]=calcular_u_target(s.t_pos0,30);
u_target_0=u_target_0/vecnorm(u_target_0);
s.t_vel0 = V_T*u_target_0;


V_M=300;
[s.m_vel0,~,~,~]=triangulo_colision_v_m0_etiquetado_validez_lead(s.t_pos0,[0;0;0],s.t_vel0,V_M,false);


%Condicones
s.r_impact_threshold = 5;
s.min_Vc_for_tgo     = 5;

%Errores de lanzamiento y calculo de v inicial target
s.m_elevacion_err_deg= 0;
s.m_azimut_err_deg=0;
s.t_elevacion_err_deg= 0;
s.t_azimut_err_deg=0;

%Target
target_parameters.target_type='NON_MANEUVER'; %['NON_MANEUVER' 'STEP' 'RAMP' 'PARABOLIC' 'PERIODIC' 'REACTIVE' 'BANG_BANG_STOCHASTIC' 'DRONE_STOP_AND_GO' 'DRONE_REVERSION' ] ['DRONE_CIRCLE'] Drone circle y weave3d no se emplean para las comparativas.


guidance_parameters.law_type='TPN';
guidance_parameters.N_PROGRAMADO=0;
guidance_parameters.tgo_factor_protection=10;


%estimación tgo
tgo_estimacion.type='BASE'; %['BASE' 'MEJORADO']
%Se contruye s
s.tgo_estimacion=tgo_estimacion;
s.guidance_parameters=guidance_parameters;
s.target_parameters=target_parameters;

sim = sim_3d(s);

if sim.impact
    fprintf('Intercept at t = %.3f s, final miss = %.3f m\n', sim.impact_time, sim.miss_distance);
else
    fprintf('No intercept. Miss Distance = %.3f m at t = %.3f s\n', sim.miss_distance, sim.t_state(find(sim.range==min(sim.range)+eps)));
end


g0 = 9.81;
r_thr = s.r_impact_threshold;  
 
% Indices de tiempo
t_state = sim.t_state;  % tiempos en los estados (posiciones, range)
t_step  = sim.t_step;   % tiempos en los pasos   (a_cmd, a_act, Vc)
 
% Normas de aceleración
a_t_n = vecnorm(sim.a_t) / g0;  % [g]
a_act_n = vecnorm(sim.a_act) / g0;  % [g]
 
% Punto de impacto: ultimo instante de t_state
idx_impact = numel(t_state);
r_impact   = sim.range(idx_impact);
 
% -------------------------------------------------------------------------
% FIGURA 1 — Trayectoria 3D
% -------------------------------------------------------------------------
figure('Name','Trayectoria tridimensional — Verificación del triángulo de colisión', ...
    'Units','normalized','Position',[0.05 0.1 0.55 0.75]);
 
plot3(sim.m_pos(1,:), sim.m_pos(2,:), sim.m_pos(3,:), ...
    'b-', 'LineWidth', 1.8, 'DisplayName', 'Misil'); hold on;
plot3(sim.t_pos(1,:), sim.t_pos(2,:), sim.t_pos(3,:), ...
    'r-', 'LineWidth', 1.8, 'DisplayName', 'Objetivo');
 
% Puntos de inicio
plot3(sim.m_pos(1,1), sim.m_pos(2,1), sim.m_pos(3,1), ...
    'bs', 'MarkerFaceColor','b', 'MarkerSize', 8, 'DisplayName', 'Posición inicial de misil');
plot3(sim.t_pos(1,1), sim.t_pos(2,1), sim.t_pos(3,1), ...
    'rs', 'MarkerFaceColor','r', 'MarkerSize', 8, 'DisplayName', 'Posición inicial del objetivo');
 
% Punto de impacto
plot3(sim.m_pos(1,end), sim.m_pos(2,end), sim.m_pos(3,end), ...
    'kx', 'MarkerSize', 12, 'LineWidth', 2.5, 'DisplayName', ...
    sprintf('Impacto (t=%.2f s, distancia de fallo=%.2f m)', sim.impact_time, 0));
grid on; box on;
xlabel('Downrange [m]'); ylabel('Crossrange [m]'); zlabel('Altitud [m]');
legend('Location','best'); view(35, 20);
 
% -------------------------------------------------------------------------
% FIGURA 2 — Alcance vs tiempo
% -------------------------------------------------------------------------
figure('Name','Alcance vs tiempo', ...
    'Units','normalized','Position',[0.35 0.55 0.45 0.35]);
 
plot(t_state, sim.range, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Alcance R(t)');
hold on;
 
% Línea horizontal del umbral de impacto
yline(r_thr, 'r--', 'LineWidth', 1.4, ...
    'Label', sprintf('Umbral impacto: %g m', r_thr), ...
    'LabelHorizontalAlignment', 'left', ...
    'DisplayName', sprintf('Umbral impacto: %g m', r_thr));
 
% Cruz en el punto de impacto
if sim.impact
    plot(t_state(idx_impact), r_impact, ...
        'kx', 'MarkerSize', 12, 'LineWidth', 2.5, ...
        'DisplayName', sprintf('Impacto (t=%.2f s, R=%.2f m)', ...
        sim.impact_time, r_impact));
end
grid on; box on;
xlabel('Tiempo [s]'); ylabel('Alcance [m]');
title('Alcance misil–target vs tiempo');
legend('Location','northeast');
ylim([0, max(sim.range)*1.05]);
 
% -------------------------------------------------------------------------
% FIGURA 3 — Aceleraciones comandada y actuada
% -------------------------------------------------------------------------
figure('Name','Aceleraciones — TPN verificación', ...
    'Units','normalized','Position',[0.35 0.1 0.45 0.35]);
 
plot(t_step, a_act_n, 'b-',  'LineWidth', 1.6, 'DisplayName', 'Aceleración del misil');
hold on;
plot(t_step, a_t_n, 'r--', 'LineWidth', 1.6, 'DisplayName', 'Aceleración del objetivo');
  
% Marca de impacto
if sim.impact
    xline(sim.impact_time, 'k--', 'LineWidth', 1.2, ...
        'Label', sprintf('Instante del impacto = %.2f s', sim.impact_time), ...
        'LabelHorizontalAlignment', 'right', ...
        'DisplayName', 'Instante de impacto');
end
grid on; box on;
xlabel('Tiempo [s]'); ylabel('Aceleración lateral [g]');

legend('Location','northwest');
ylim([0, max(max(a_act_n), s.a_max_g)*0.1]);

% =========================================================================
% EXPORTACIÓN A PDF VECTORIAL PARA LATEX
% =========================================================================
% ruta_fig = 'C:\Users\benja\Desktop\UNI\TFG\Figuras';
% if ~exist(ruta_fig,'dir'), mkdir(ruta_fig); end
% w_solo = 14; h_solo = 9;
% 
% fig_export = {
%     'Trayectoria 3D — Verificación triángulo de colisión', w_solo, h_solo, 'verif_tray_3D';
%     'Alcance vs tiempo',                                    w_solo, h_solo, 'verif_alcance';
%     'Aceleraciones — TPN verificación',                     w_solo, h_solo, 'verif_acel';
% };
% 
% for ir = 1:size(fig_export,1)
%     fh = findobj('Type','figure','Name',fig_export{ir,1});
%     if isempty(fh), continue; end
%     fh = fh(1); fh.Units='centimeters'; fh.Position(3:4)=[fig_export{ir,2} fig_export{ir,3}];
%     exportgraphics(fh, fullfile(ruta_fig,[fig_export{ir,4} '.pdf']), ...
%         'ContentType','vector','BackgroundColor','white');
%     fprintf('Exportado: %s.pdf\n', fig_export{ir,4});
% end
