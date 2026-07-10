close all;clear ;
%Escenario que se configura con aceleracion del misil y target nulos,
%verificando la colision con cero error inicial
s = struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

s.dt = 0.01; s.Tmax = 30;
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
target_parameters.target_type='STEP'; %['NON_MANEUVER' 'STEP' 'RAMP' 'PARABOLIC' 'PERIODIC' 'REACTIVE' 'BANG_BANG_STOCHASTIC' 'DRONE_STOP_AND_GO' 'DRONE_REVERSION' ] ['DRONE_CIRCLE'] Drone circle y weave3d no se emplean para las comparativas.
target_parameters.a_tlatmax_g= 7;
target_parameters.t_on=5;
target_parameters.t_off=15;

target_parameters.e_ref=[0;1;0];

guidance_parameters.law_type='TPN';
guidance_parameters.N_PROGRAMADO=3;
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

 
% =========================================================================
% PLOTEO — Trayectoria ilustrativa: maniobra STEP
% Ejecutar tras el script de simulacion correspondiente.
% Figuras: trayectoria 3D, alcance, aceleraciones misil,
%          aceleración del objetivo y dirección, ventana de maniobra.
% =========================================================================

g0 = 9.81;
nombre_maniobra = 'Escalón (STEP)';  % Cambiar segun maniobra

% --- Datos temporales ---
t_st = sim.t_state;   % tiempos de estado [s]
t_sp = sim.t_step;    % tiempos de paso   [s]

% --- Normas de aceleración del misil ---
a_cmd_n = vecnorm(sim.a_cmd) / g0;   % [g]
a_act_n = vecnorm(sim.a_act) / g0;   % [g]

% --- Aceleración del objetivo ---
a_t_n   = vecnorm(sim.a_t) / g0;     % [g] norma

% --- Ventana de maniobra ---
t_on  = target_parameters.t_on;
t_off = target_parameters.t_off;

% --- Indices de ventana de maniobra sobre t_state ---
idx_man = t_st >= t_on & t_st <= t_off;
% Indices sobre t_step
idx_man_sp = t_sp >= t_on & t_sp <= t_off;

% --- Impacto ---
if sim.impact
    str_impacto = sprintf('Intercepción (t = %.2f s, distancia de fallo = 0 m)', ...
        sim.impact_time);
else
    % Tiempo del minimo alcance
    [~, idx_min_r] = min(sim.range);
    t_min_r = sim.t_state(idx_min_r);
    str_impacto = sprintf('Sin intercepción (distancia de fallo = %.2f m, t = %.2f s)', ...
        sim.miss_distance, t_min_r);
end

% =========================================================================
% FIGURA 1 — Trayectoria 3D completa
% =========================================================================
figure('Name',['Trayectoria 3D — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.01 0.52 0.48 0.44]);

plot3(sim.m_pos(1,:), sim.m_pos(2,:), sim.m_pos(3,:), ...
    'b','LineWidth',1.8,'DisplayName','Trayectoria del misil'); hold on;
plot3(sim.t_pos(1,:), sim.t_pos(2,:), sim.t_pos(3,:), ...
    'r','LineWidth',1.8,'DisplayName','Trayectoria del objetivo');

% Inicio
plot3(sim.m_pos(1,1),sim.m_pos(2,1),sim.m_pos(3,1), ...
    'bs','MarkerFaceColor','b','MarkerSize',8,'DisplayName','Posición inicial del misil');
plot3(sim.t_pos(1,1),sim.t_pos(2,1),sim.t_pos(3,1), ...
    'rs','MarkerFaceColor','r','MarkerSize',8,'DisplayName','Posición inicial del objetivo');

% %Impacto
% plot3(nan,nan,nan, ...
%     'rx','MarkerSize',12,'LineWidth',2.5,'DisplayName',str_impacto);
grid on; box on;
xlabel('Downrange [m]'); ylabel('Crossrange [m]'); zlabel('Altitud [m]');
legend('Location','southeast'); 
% 
% % =========================================================================
% % FIGURA 2 — Trayectoria 3D en ventana de maniobra (zoom)
% % =========================================================================
% figure('Name',['Ventana de maniobra 3D — ' nombre_maniobra], ...
%     'Units','normalized','Position',[0.51 0.52 0.48 0.44]);
% 
% % Todos la trayectoria en gris tenue
% plot3(sim.m_pos(1,:),sim.m_pos(2,:),sim.m_pos(3,:), ...
%     '-','Color',[0.7 0.8 1],'LineWidth',0.4,'HandleVisibility','off'); hold on;
% plot3(sim.t_pos(1,:),sim.t_pos(2,:),sim.t_pos(3,:), ...
%     '-','Color',[1 0.75 0.75],'LineWidth',0.4,'HandleVisibility','off');
% 
% % Ventana de maniobra en color
% if any(idx_man)
%     plot3(sim.m_pos(1,idx_man),sim.m_pos(2,idx_man),sim.m_pos(3,idx_man), ...
%         'b','LineWidth',2.2,'DisplayName','Misil en ventana de maniobra');
%     plot3(sim.t_pos(1,idx_man),sim.t_pos(2,idx_man),sim.t_pos(3,idx_man), ...
%         'r','LineWidth',2.2,'DisplayName', 'Objetivo en ventana de maniobra');
% 
% end
% 
% % Marcadores de inicio y fin de maniobra (objetivo y misil)
% if any(idx_man)
%     [~,i0] = min(abs(t_st - t_on));
%     % Inicio: triangulo (^)
%     plot3(sim.t_pos(1,i0),sim.t_pos(2,i0),sim.t_pos(3,i0), ...
%         'r^','MarkerFaceColor','r','MarkerSize',9, ...
%         'DisplayName','Posición del objetivo en el inicio de la maniobra');
%     plot3(sim.m_pos(1,i0),sim.m_pos(2,i0),sim.m_pos(3,i0), ...
%         'b^','MarkerFaceColor','b','MarkerSize',9, ...
%         'DisplayName','Posición del misil en el inicio de la maniobra');
%     [~,i1] = min(abs(t_st - t_off));
%     if i1 <= numel(t_st)
%         % Fin: circulo (o)
%         plot3(sim.t_pos(1,i1),sim.t_pos(2,i1),sim.t_pos(3,i1), ...
%             'ro','MarkerFaceColor','r','MarkerSize',9, ...
%             'DisplayName','Posición del objetivo en el fin de la maniobra');
%         plot3(sim.m_pos(1,i1),sim.m_pos(2,i1),sim.m_pos(3,i1), ...
%             'bo','MarkerFaceColor','b','MarkerSize',9, ...
%             'DisplayName','Posición del misil en el fin de la maniobra');
%     end
% end
% 
% grid on; box on;
% xlabel('Downrange [m]'); ylabel('Crossrange [m]'); zlabel('Altitud [m]');
% 
% legend('Location','best'); view(20,20);
% % Zoom automatico sobre la ventana de maniobra
% if any(idx_man)
%     x_man = [sim.m_pos(1,idx_man), sim.t_pos(1,idx_man)];
%     y_man = [sim.m_pos(2,idx_man), sim.t_pos(2,idx_man)];
%     z_man = [sim.m_pos(3,idx_man), sim.t_pos(3,idx_man)];
%     margen = 150;
%     xlim([min(x_man)-margen, max(x_man)+margen]);
%     ylim([min(y_man)-margen, max(y_man)+margen]);
%     zlim([min(z_man)-margen, max(z_man)+margen]);
% end

% =========================================================================
% FIGURA 3 — Alcance vs tiempo
% =========================================================================
figure('Name',['Alcance — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.01 0.04 0.31 0.42]);

plot(t_st, sim.range, 'b-','LineWidth',1.8,'DisplayName','Alcance objetivo–misil');
hold on;

% Sombreado ventana de maniobra
yl = [0, max(sim.range)*1.05];

% Umbral de impacto
yline(s.r_impact_threshold,'r--','LineWidth',1.4, ...
    'Label',sprintf('Umbral: %g m', s.r_impact_threshold), ...
    'LabelHorizontalAlignment','left', ...
    'DisplayName',sprintf('Umbral impacto: %g m', s.r_impact_threshold));

% Punto de impacto
if sim.impact
    [~,idx_imp] = min(abs(t_st - sim.impact_time));
    plot(t_st(idx_imp), sim.range(idx_imp), ...
        'kx','MarkerSize',12,'LineWidth',2.5, ...
        'DisplayName',sprintf('Intercepción (t = %.2f s)', sim.impact_time));
end

ylim(yl); grid on; box on;
xlabel('Tiempo [s]'); ylabel('Alcance objetivo–misil [m]');

% % =========================================================================
% % FIGURA 4 — Aceleraciones del misil (comandada y actuada)
% % =========================================================================
% figure('Name',['Aceleración del misil — ' nombre_maniobra], ...
%     'Units','normalized','Position',[0.34 0.04 0.31 0.42]);
% 
% yl2 = [0, max(max(a_cmd_n), s.a_max_g)*1.15];
% patch([t_on t_off t_off t_on], [yl2(1) yl2(1) yl2(2) yl2(2)], ...
%     [1 0.85 0.6],'FaceAlpha',0.35,'EdgeColor','none', ...
%     'DisplayName','Ventana de maniobra del objetivo'); hold on;
% 
% plot(t_sp, a_cmd_n,'b-','LineWidth',1.6,'DisplayName','Aceleración comandada del misil');
% plot(t_sp, a_act_n,'r--','LineWidth',1.6,'DisplayName','Aceleración actuada del misil');
% 
% yline(s.a_max_g,'k:','LineWidth',1.2, ...
%     'Label',sprintf('a_{max} = %g g', s.a_max_g), ...
%     'LabelHorizontalAlignment','left', ...
%     'DisplayName',sprintf('Límite de saturación: %g g', s.a_max_g));
% 
% if sim.impact
%     xline(sim.impact_time,'k--','LineWidth',1.2, ...
%         'Label',sprintf('t_{int} = %.2f s', sim.impact_time), ...
%         'LabelHorizontalAlignment','right');
% end
% 
% ylim(yl2); grid on; box on;
% xlabel('Tiempo [s]'); ylabel('Aceleración lateral [g]');
% 
% legend('Location','northeast');

% =========================================================================
% FIGURA 5 — Magnitud de la aceleración del objetivo
% =========================================================================
figure('Name',['Magnitud aceleración del objetivo — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.67 0.04 0.31 0.42]);

yl3 = [0, max(a_t_n)*1.15 + 0.1];

plot(t_sp, a_t_n,'r-','LineWidth',1.8,'DisplayName','Magnitud aceleración del objetivo'); hold on

if sim.impact
    xline(sim.impact_time,'k--','LineWidth',1.0, ...
        'Label',sprintf('t_{int} = %.2f s', sim.impact_time), ...
        'LabelHorizontalAlignment','right', ...
        'HandleVisibility','off');
end
ylim(yl3); grid on; box on;
xlabel('Tiempo [s]'); ylabel('Magnitud aceleración del objetivo [g]');

% =========================================================================
% FIGURA 6 — Dirección de la aceleración del objetivo (3 subplots, acotado
%             a la ventana de maniobra [t_on, t_off])
% =========================================================================
% =========================================================================
% FIGURA X — Dirección de la aceleración del objetivo (componentes u_a_T)
%             acotada a la ventana de maniobra
% =========================================================================
mask_sp    = t_sp >= t_on & t_sp <= t_off;
t_sp_man   = t_sp(mask_sp);
u_at_man   = sim.u_a_t(:, mask_sp);

etiquetas_comp = {'Componente Downrange\n de $\\hat{u}_{1}$', 'Componente Crossrange\n de $\\hat{u}_{1}$', 'Componente Altitud\n de $\\hat{u}_{1}$'};
colores_comp   = {'b','r',[0 0.6 0]};
comp_labels = {'Downrange','Crossrange','Altitud'};
for ic = 1:3
    figure('Name',sprintf('Dirección aceleración del objetivo — Comp %s — %s', ...
        comp_labels{ic}, nombre_maniobra), ...
        'Units','normalized','Position',[0.67 0.04+(ic-1)*0.17 0.31 0.16]);

    plot(t_sp_man, u_at_man(ic,:), ...
        'Color',colores_comp{ic},'LineWidth',1.6);
    hold on;
    yline(0,'k:','LineWidth',0.8,'HandleVisibility','off');
    if sim.impact && sim.impact_time >= t_on && sim.impact_time <= t_off
        xline(sim.impact_time,'k--','LineWidth',1.0, ...
            'Label',sprintf('t_{int}=%.2f s', sim.impact_time), ...
            'LabelHorizontalAlignment','right','HandleVisibility','off');
    end
    ylim([-1.15 1.15]); grid on; box on;
    xlabel('Tiempo [s]'); ylabel(sprintf(etiquetas_comp{ic}),'Interpreter', 'latex');
end

% =========================================================================
% FIGURA X+1 — Velocidad de cierre vs tiempo
% =========================================================================
figure('Name',['Velocidad de cierre — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.01 0.04 0.31 0.42]);

plot(t_sp, sim.Vc,'b-','LineWidth',1.8,'DisplayName','Velocidad de cierre');
hold on;
idx0 = abs(sim.Vc) < 5.89;
plot(t_sp(idx0), zeros(sum(idx0),1), 'rx','LineWidth',1.8, 'DisplayName', 'Cruce por 0')

yl_vc = [min(sim.Vc)*1.05, max(sim.Vc)*1.05];

if sim.impact
    [~,idx_imp_sp] = min(abs(t_sp - sim.impact_time));
    plot(t_sp(idx_imp_sp), sim.Vc(idx_imp_sp), ...
        'kx','MarkerSize',12,'LineWidth',2.5, ...
        'DisplayName',sprintf('Intercepción (t = %.2f s)', sim.impact_time));
end

ylim(yl_vc); grid on; box on;
xlabel('Tiempo [s]'); ylabel('Velocidad de cierre [m/s]');
legend


% =========================================================================
% FIGURA X+2 — Dirección de la velocidad del objetivo en ventana de maniobra
% =========================================================================
mask_st  = t_st >= t_on & t_st <= t_off;
t_st_man = t_st(mask_st);
t_vel_man = sim.t_vel(:, mask_st);
% Vector unitario de velocidad del objetivo
spd_man   = vecnorm(t_vel_man);
spd_man(spd_man < 1e-6) = 1;  % evitar division por cero
u_tvel_man = t_vel_man ./ spd_man;

etiquetas_vel = {'Componente Downrange\n de la velocidad del objetivo', 'Componente Crossrange\n de la velocidad del objetivo', 'Componente Altitud\n de la velocidad del objetivo'};

for ic = 1:3
    figure('Name',sprintf('Dirección velocidad del objetivo — Comp %s — %s', ...
        comp_labels{ic}, nombre_maniobra), ...
        'Units','normalized','Position',[0.34 0.04+(ic-1)*0.17 0.31 0.16]);

    plot(t_st_man, u_tvel_man(ic,:), ...
        'Color',colores_comp{ic},'LineWidth',1.6);
    hold on;
    yline(0,'k:','LineWidth',0.8,'HandleVisibility','off');
    if sim.impact && sim.impact_time >= t_on && sim.impact_time <= t_off
        [~,idx_imp_st] = min(abs(t_st_man - sim.impact_time));
        xline(t_st_man(idx_imp_st),'k--','LineWidth',1.0, ...
            'Label',sprintf('t_{int}=%.2f s', sim.impact_time), ...
            'LabelHorizontalAlignment','right','HandleVisibility','off');
    end
    ylim([-1.15 1.15]); grid on; box on;
    xlabel('Tiempo [s]'); ylabel(sprintf(etiquetas_vel{ic}),'Interpreter', 'latex');
end

% % =========================================================================
% % EXPORTACIÓN A PDF VECTORIAL PARA LATEX
% % Ajusta ruta_fig segun tu directorio de figuras
% % =========================================================================
% ruta_fig = 'C:\Users\benja\Desktop\UNI\TFG\Figuras';
% if ~exist(ruta_fig,'dir'), mkdir(ruta_fig); end
% 
% % Definir tamaños en cm
% w_solo = 14; h_solo = 9;  % standalone (~\textwidth)
% w_sub  = 7.5;  h_sub  = 6;   % subfigura (~0.48\textwidth)
% 
% % Mapa: nombre figura → [ancho alto] y nombre archivo
% fig_export = {
%     ['Trayectoria 3D — ' nombre_maniobra],          w_solo, h_solo, 'tray_3D';
%     ['Ventana de maniobra 3D — ' nombre_maniobra],   w_solo, h_solo, 'tray_ventana_3D';
%     ['Alcance — ' nombre_maniobra],                  w_sub,  h_sub,  'tray_alcance';
%     ['Aceleración del misil — ' nombre_maniobra],    w_solo, h_solo, 'tray_acel_misil';
%     ['Magnitud aceleración del objetivo — ' nombre_maniobra], w_solo, h_solo, 'tray_acel_obj';
%     ['Velocidad de cierre — ' nombre_maniobra],      w_solo, h_solo, 'tray_Vc';
% };
% 
% comp_export = {'Downrange','Crossrange','Altitud'};
% for ic = 1:3
%     fig_export(end+1,:) = {
%         sprintf('Dirección aceleración del objetivo — Comp %s — %s', comp_export{ic}, nombre_maniobra), ...
%         w_sub, h_sub, sprintf('tray_uat_%s', lower(comp_export{ic}))};
%     fig_export(end+1,:) = {
%         sprintf('Dirección velocidad del objetivo — Comp %s — %s', comp_export{ic}, nombre_maniobra), ...
%         w_sub, h_sub, sprintf('tray_utvel_%s', lower(comp_export{ic}))};
% end
% 
% for ir = 1:size(fig_export,1)
%     fig_name  = fig_export{ir,1};
%     w_cm      = fig_export{ir,2};
%     h_cm      = fig_export{ir,3};
%     fname_out = fig_export{ir,4};
%     fh = findobj('Type','figure','Name',fig_name);
%     if isempty(fh), continue; end
%     fh = fh(1);
%     fh.Units = 'centimeters';
%     fh.Position(3:4) = [w_cm h_cm];
%     exportgraphics(fh, fullfile(ruta_fig, [fname_out '.pdf']), ...
%         'ContentType','vector','BackgroundColor','white');
%     fprintf('Exportado: %s.pdf\n', fname_out);
% end

% =========================================================================
% FIGURA — Proyección de a_t sobre el LOS: dot(a_t, u_los)
%          Debe ser ~0 si la maniobra es perpendicular al LOS
%          Se representa en todo el engagement (no solo ventana)
% =========================================================================
% u_los está definido en t_step (sim.u_los_rate usa t_step)
% a_t también en t_step → producto escalar directo

% u_los en t_step: calcular desde posiciones en t_state interpolando
% Usamos sim.u_los si existe, si no lo reconstruimos desde posiciones
if isfield(sim,'u_los')
    u_los_sp = sim.u_los;   % 3 x N_step

end

t_vel_sp = sim.t_vel(:, 1:end-1);
u_tvel_sp = t_vel_sp ./ vecnorm(t_vel_sp);
dot_utvel_uat = dot(u_tvel_sp, sim.u_a_t);
  

figure('Name', ['Proyección $\mathbf{a}_T \cdot \hat{u}_{1}$ — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.67 0.55 0.31 0.35]);

plot(t_sp, dot_utvel_uat, 'k-', 'LineWidth', 1.6);
hold on;
yline(0, 'k:', 'LineWidth', 0.8);

% Sombreado ventana de maniobra activa
yl_dot = max(abs(dot_utvel_uat))*1.3 + 0.05;
mask_active = t_sp >= t_on & t_sp <= t_off;
if any(mask_active)
    patch([t_sp(find(mask_active,1,'first')) t_sp(find(mask_active,1,'last')) ...
           t_sp(find(mask_active,1,'last')) t_sp(find(mask_active,1,'first'))], ...
          [-yl_dot -yl_dot yl_dot yl_dot], ...
          [1 0.85 0.6],'FaceAlpha',0.35,'EdgeColor','none');
end

if sim.impact
    xline(sim.impact_time,'k--','LineWidth',1.0, ...
        'Label',sprintf('t_{int}=%.2f s', sim.impact_time), ...
        'LabelHorizontalAlignment','right','HandleVisibility','off');
end
ylim([-yl_dot yl_dot]); grid on; box on;
xlabel('Tiempo [s]');
ylabel('$\hat{\mathbf{v}}_T \cdot \hat{\mathbf{u}}_{1}$ ','Interpreter','latex');
