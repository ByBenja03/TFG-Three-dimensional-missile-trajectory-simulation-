close all;clear ;
%Escenario que se configura con aceleracion del misil y target nulos,
%verificando la colision con cero error inicial
s = struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

s.dt = 0.01; s.Tmax = 20;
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
target_parameters.target_type='REACTIVE'; 
target_parameters.a_tlatmax_g= 7;
% target_parameters.t_on=5;
% target_parameters.t_off=15;


target_parameters.e_ref=[0;1;0];

%Target reactivo
target_parameters.reactive_type='BREAK_TURN';
target_parameters.reactive.r_trigger   = 1500;
target_parameters.reactive.r_release   = 2000;%Si no lo pongo solo se sale por time
target_parameters.reactive.t_active_min = 2.0; %Segundos
target_parameters.reactive.t_active_max = Inf;
target_parameters.reactive.only_once    = true;
target_parameters.break_turn_mode='OUT_OF_PLANE';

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
nombre_maniobra = 'Break Turn fuera del plano de enfrentamiento';  

% --- Datos temporales ---
t_st = sim.t_state;   % tiempos de estado [s]
t_sp = sim.t_step;    % tiempos de paso   [s]

% --- Normas de aceleración del misil ---
a_cmd_n = vecnorm(sim.a_cmd) / g0;   % [g]
a_act_n = vecnorm(sim.a_act) / g0;   % [g]

% --- Aceleración del objetivo ---
a_t_n   = vecnorm(sim.a_t) / g0;     % [g] norma

% --- Ventana de maniobra ---
% t_on reactivo: primer instante donde a_t deja de ser nulo
% (el blanco empieza a maniobrar cuando R < r_trigger)


% % t_on reactivo: instante en que R cruza r_trigger hacia abajo
% r_trigger = target_parameters.reactive.r_trigger;
% r_release = target_parameters.reactive.r_release;
% 
% % Cruce de r_trigger: primer instante donde range < r_trigger
% idx_trigger = find(sim.range < r_trigger, 1, 'first');
% if ~isempty(idx_trigger)
%     t_on = t_st(idx_trigger);
% else
%     t_on = t_st(end);
% end
% 
% % Cruce de r_release: primer instante tras t_on donde range > r_release
% % O si hay impacto, t_off = impact_time
% if sim.impact
%     t_off = sim.impact_time;
% else
%     idx_release = find(t_st > t_on & sim.range > r_release, 1, 'first');
%     if ~isempty(idx_release)
%         t_off = t_st(idx_release);
%     else
%         t_off = t_st(end);
%     end
% end
idx_activo = find(a_t_n > 0.1*g0, 1, 'first');  % umbral pequeño para ignorar ruido
if ~isempty(idx_activo)
    t_on  = t_sp(idx_activo);
else
    t_on  = 0;
end

% t_off reactivo: último instante donde a_t es no nulo
idx_activo_end = find(a_t_n > 0.1*g0, 1, 'last');
if ~isempty(idx_activo_end)
    t_off = t_sp(idx_activo_end);
else
    t_off = t_sp(end);
end


% --- Indices de ventana de maniobra sobre t_state ---
idx_man = t_st >= t_on & t_st <= t_off;
% Indices sobre t_step
idx_man_sp = t_sp >= t_on & t_sp <= t_off;

% --- Impacto ---
if sim.impact
    str_impacto = sprintf('Intercepción (t = %.2f s, \n distancia de fallo = 0 m)', ...
        sim.impact_time);
else
    % Tiempo del minimo alcance
    [~, idx_min_r] = min(sim.range);
    t_min_r = sim.t_state(idx_min_r);
    str_impacto = sprintf('Sin intercepción\n (distancia de fallo = %.2f m,\n t = %.2f s)', ...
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

%Impacto
plot3(nan,nan,nan, ...
    'rx','MarkerSize',12,'LineWidth',2.5,'DisplayName',str_impacto);

grid on; box on;
xlabel('Downrange [m]'); ylabel('Crossrange [m]'); zlabel('Altitud [m]');
legend('Location','best','FontSize', 6); %view(35,20);

% % =========================================================================
% % FIGURA 2 — Trayectoria 3D en ventana de maniobra (zoom)
% % =========================================================================
% figure('Name',['Ventana de maniobra 3D — ' nombre_maniobra], ...
%     'Units','normalized','Position',[0.51 0.52 0.48 0.44]);
% 
% % Todos la trayectoria en gris tenue
% plot3(sim.m_pos(1,:),sim.m_pos(2,:),sim.m_pos(3,:), ...
%     '--','Color',[0.7 0.8 1],'LineWidth',0.4,'HandleVisibility','off'); hold on;
% plot3(sim.t_pos(1,:),sim.t_pos(2,:),sim.t_pos(3,:), ...
%     '--','Color',[1 0.75 0.75],'LineWidth',0.4,'HandleVisibility','off');
% 
% % Ventana de maniobra en color
% if any(idx_man)
%     plot3(sim.m_pos(1,idx_man),sim.m_pos(2,idx_man),sim.m_pos(3,idx_man), ...
%         'b','LineWidth',1.8,'DisplayName','Misil en ventana de maniobra');
%     plot3(sim.t_pos(1,idx_man),sim.t_pos(2,idx_man),sim.t_pos(3,idx_man), ...
%         'r','LineWidth',1.8,'DisplayName', 'Objetivo en ventana de maniobra');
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
% 
% end
% plot3(sim.m_pos(1,end),sim.m_pos(2,end),sim.m_pos(3,end), ...
%     'kx','MarkerSize',12,'LineWidth',2.5,'DisplayName',str_impacto);
% 
% 
% grid on; box on;
% xlabel('X — Alcance [m]'); ylabel('Y — Lateral [m]'); zlabel('Z — Altitud [m]');
% title(['Ventana de maniobra 3D — ' nombre_maniobra]);
% legend('Location','best','FontSize',8); view(35,20);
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
yl = [0, max(sim.range)*1.05];
figure('Name',['Alcance — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.01 0.04 0.31 0.42]);

plot(t_st, sim.range, 'b-','LineWidth',1.8,'DisplayName','Alcance objetivo–misil');
hold on;


% Umbral de impacto
yline(s.r_impact_threshold,'r--','LineWidth',1.4, ...
    'Label',sprintf('Umbral: %g m', s.r_impact_threshold), ...
    'LabelHorizontalAlignment','left', ...
    'DisplayName',sprintf('Umbral impacto: %g m', s.r_impact_threshold));
yline(s.target_parameters.reactive.r_trigger,'r--','LineWidth',1.4, ...
    'Label',sprintf('Distancia de activación: %g m',s.target_parameters.reactive.r_trigger ), ...
    'LabelHorizontalAlignment','left', ...
    'DisplayName',sprintf('Distancia de activación: %g m', s.target_parameters.reactive.r_trigger));

yline(s.target_parameters.reactive.r_release,'r--','LineWidth',1.4, ...
    'Label',sprintf('Distancia de seguridad: %g m', s.target_parameters.reactive.r_release), ...
    'LabelHorizontalAlignment','left', ...
    'DisplayName',sprintf('Distancia de seguridad: %g m', s.target_parameters.reactive.r_release));


% Punto de impacto
if sim.impact
    [~,idx_imp] = min(abs(t_st - sim.impact_time));
    plot(t_st(idx_imp), sim.range(idx_imp), ...
        'kx','MarkerSize',12,'LineWidth',2.5, ...
        'DisplayName',sprintf('Intercepción (t = %.2f s)', sim.impact_time));
end

ylim(yl); grid on; box on;
xlabel('Tiempo [s]'); ylabel('Alcance [m]');


% =========================================================================
% FIGURA 4 — Aceleraciones del misil (comandada y actuada)
% =========================================================================
% =========================================================================
% FIGURA X — Aceleración comandada del misil
% =========================================================================
figure('Name',['Aceleración comandada del misil — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.34 0.04 0.31 0.42]);

yl2 = [0, max(max(a_cmd_n), s.a_max_g)*1.15];
plot(t_sp, a_cmd_n,'b-','LineWidth',1.6);
hold on;
yline(s.a_max_g,'k:','LineWidth',1.2, ...
    'Label',sprintf('a_{max} = %g g', s.a_max_g), ...
    'LabelHorizontalAlignment','left', ...
    'HandleVisibility','off');
if sim.impact
    xline(sim.impact_time,'k--','LineWidth',1.2, ...
        'Label',sprintf('t_{int} = %.2f s', sim.impact_time), ...
        'LabelHorizontalAlignment','right', ...
        'HandleVisibility','off');
end
ylim(yl2); grid on; box on;
xlabel('Tiempo [s]');
ylabel('Aceleración comandada del misil [g]');

% =========================================================================
% FIGURA X+1 — Aceleración actuada del misil
% =========================================================================
figure('Name',['Aceleración actuada del misil — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.34 0.24 0.31 0.42]);

yl3_act = [0, max(max(a_act_n), s.a_max_g)*1.15];
plot(t_sp, a_act_n,'r-','LineWidth',1.6);
hold on;
yline(s.a_max_g,'k:','LineWidth',1.2, ...
    'Label',sprintf('a_{max} = %g g', s.a_max_g), ...
    'LabelHorizontalAlignment','left', ...
    'HandleVisibility','off');
if sim.impact
    xline(sim.impact_time,'k--','LineWidth',1.2, ...
        'Label',sprintf('t_{int} = %.2f s', sim.impact_time), ...
        'LabelHorizontalAlignment','right', ...
        'HandleVisibility','off');
end
ylim(yl3_act); grid on; box on;
xlabel('Tiempo [s]');
ylabel('Aceleración actuada del misil [g]');
% =========================================================================
% FIGURA 5 — Magnitud de la aceleración del objetivo
% =========================================================================
figure('Name',['Magnitud aceleración del objetivo — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.67 0.04 0.31 0.42]);

yl3 = [0, max(a_t_n)*1.15 + 0.1];
plot(t_sp, a_t_n,'r-','LineWidth',1.8); hold on

if sim.impact
    xline(sim.impact_time,'k--','LineWidth',1.0);
end
ylim(yl3); grid on; box on;
xlabel('Tiempo [s]'); ylabel('Módulo de la aceleración del objetivo [g]');



% =========================================================================
% FIGURA X — Componentes de la aceleración del objetivo acotadas
%             a la ventana de maniobra [t_on, t_off]
%             Una figura por componente, sin leyenda, ylabel en LaTeX
% =========================================================================
mask_sp1  = t_sp >= t_on-2*s.dt & t_sp <= t_off+2*s.dt;
t_sp_man = t_sp(mask_sp1);
at_man   = sim.a_t(:, mask_sp1) / g0;

etiquetas_aT = {
    '$a_{T,\mathrm{dr}}$ [g]', ...
    '$a_{T,\mathrm{cr}}$ [g]', ...
    '$a_{T,\mathrm{alt}}$ [g]'};
colores_comp  = {'b', 'r', [0 0.6 0]};
comp_labels   = {'Downrange', 'Crossrange', 'Altitud'};

for ic = 1:3
    figure('Name', sprintf('Aceleración del objetivo — Comp %s — %s', ...
        comp_labels{ic}, nombre_maniobra), ...
        'Units','normalized','Position',[0.67 0.04+(ic-1)*0.17 0.31 0.16]);

    plot(t_sp_man, at_man(ic,:), ...
        'Color', colores_comp{ic}, 'LineWidth', 1.6);
    hold on;
    yline(0, 'k:', 'LineWidth', 0.8);
    if sim.impact && sim.impact_time >= t_on && sim.impact_time <= t_off
        xline(sim.impact_time, 'k--', 'HandleVisibility','off');
    end
    xlim([t_on-s.dt*2 t_off+s.dt*2]); grid on; box on;
    xlabel('Tiempo [s]');
    ylabel(etiquetas_aT{ic}, 'Interpreter', 'latex');
end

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
else
    % Reconstruir u_los en t_step desde posiciones en t_state
    Rtm_st = sim.t_pos - sim.m_pos;  % 3 x N_state
    R_st   = vecnorm(Rtm_st);
    u_los_st = Rtm_st ./ R_st;       % 3 x N_state
    % Interpolar a t_step
    u_los_sp = interp1(t_st', u_los_st', t_sp', 'linear', 'extrap')';
end
dot_at_ulos = dot(sim.a_t, u_los_sp) / g0;  % [g] proyección sobre LOS

figure('Name', ['Proyección $\mathbf{a}_T \cdot \hat{u}_{LOS}$ — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.67 0.55 0.31 0.35]);

plot(t_sp, dot_at_ulos, 'k-', 'LineWidth', 1.6);
hold on;
yline(0, 'k:', 'LineWidth', 0.8);

% Sombreado ventana de maniobra activa
yl_dot = max(abs(dot_at_ulos))*1.3 + 0.05;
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
ylabel('$\mathbf{a}_T \cdot \hat{u}_{LOS}$ [g]','Interpreter','latex');


% =========================================================================
% FIGURA X+1 — Velocidad de cierre vs tiempo
% =========================================================================
figure('Name',['Velocidad de cierre — ' nombre_maniobra], ...
    'Units','normalized','Position',[0.01 0.04 0.31 0.42]);

plot(t_sp, sim.Vc,'b-','LineWidth',1.8,'DisplayName','Velocidad de cierre');
hold on;
idx0 = abs(sim.Vc) < 5.71;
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