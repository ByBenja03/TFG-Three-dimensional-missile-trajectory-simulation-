close all; clear;

% =========================================================================
% BLOQUE DRONES — Extraccion Monte Carlo: DRONE_REACTIVE_REVERSION
%
% Dron que revierte bruscamente al detectar al misil (r_trigger geometrico).
% Las reversiones son tiempos RELATIVOS desde t_activate (Poisson).
% =========================================================================

NMC=300;
sigma_err_deg=3.0; semilla_base=42;
V_drone=50; a_drone_max_g=3.0; a_tlat_min_ratio=0.5;
crossing_angle_deg=30; R0=1500;
ruta_guardado='D:\ResultadosTFG';

% Rangos sorteo reactivo
r_trigger_min=200;  r_trigger_max=800;
r_release_offset_min=100; r_release_offset_max=400;
t_active_min_lo=1;  t_active_min_hi=3;
t_active_max_lo=3;  t_active_max_hi=8;
lambda_min=0.5; lambda_max=2.0;  % reversiones relativas dentro de ventana activa

leyes_guiado={'TPN','PPN','APN'};
n_leyes=numel(leyes_guiado);

escenarios=struct();
escenarios(1).id='E1'; escenarios(1).V_M=200; escenarios(1).a_max_g=10; escenarios(1).N=3;
escenarios(2).id='E2'; escenarios(2).V_M=150; escenarios(2).a_max_g=5;  escenarios(2).N=3;
escenarios(3).id='E3'; escenarios(3).V_M=100; escenarios(3).a_max_g=3;  escenarios(3).N=3;
escenarios(4).id='E4'; escenarios(4).V_M=100; escenarios(4).a_max_g=2;  escenarios(4).N=3;
n_esc=numel(escenarios);

u_pos_base=[4000;0;2000]/norm([4000;0;2000]);
t_pos0_ref=u_pos_base*R0;
[~,u_target_TOWARD]=calcular_u_target(t_pos0_ref,crossing_angle_deg);
u_target=u_target_TOWARD;
t_pos0=u_pos_base*R0;

s_base=struct();
s_base.m_pos0=[0;0;0]; s_base.dt=0.01; s_base.Tmax=120;
s_base.use_actuator=true; s_base.rk4_type='UPDATED';
s_base.r_impact_threshold=5; s_base.min_Vc_for_tgo=5;
s_base.print_summary=false; s_base.tgo_estimacion.type='BASE';

guidance_base=struct();
guidance_base.tgo_factor_protection=10;
guidance_base.predictive_dt_factor=15;

target_base=struct();
target_base.target_type='REACTIVE';
target_base.reactive_type='DRONE_REACTIVE_REVERSION';
target_base.v_drone_max=V_drone;

res=struct(); draws_store=struct();
for i_esc=1:n_esc
    eid=escenarios(i_esc).id; res.(eid)=struct();
    for i_ley=1:n_leyes
        lf=ley2field(leyes_guiado{i_ley});
        res.(eid).(lf).miss_distance=nan(1,NMC);
        res.(eid).(lf).impact=false(1,NMC);
        res.(eid).(lf).impact_time=nan(1,NMC);
        res.(eid).(lf).a_act_max_g=nan(1,NMC);
        res.(eid).(lf).a_act_rms_g=nan(1,NMC);
        res.(eid).(lf).a_max_cmd_g=nan(1,NMC);
        res.(eid).(lf).a_rms_cmd_g=nan(1,NMC);
        res.(eid).(lf).jerk_max_g=nan(1,NMC);
        res.(eid).(lf).J_g2s=nan(1,NMC);
        res.(eid).(lf).tf=nan(1,NMC);
    end
end

for i_esc=1:n_esc
    esc=escenarios(i_esc); eid=esc.id;
    fprintf('\n=== %s | V_M=%g m/s | a_max=%g g | N=%d ===\n', ...
        eid,esc.V_M,esc.a_max_g,esc.N);
    a_tlatmax_max=a_drone_max_g;
    a_tlatmax_min_k=a_tlat_min_ratio*a_tlatmax_max;

    rng(semilla_base+i_esc);
    draws=struct();
    draws.m_elevacion_err_deg=sigma_err_deg*randn(1,NMC);
    draws.m_azimut_err_deg=sigma_err_deg*randn(1,NMC);
    draws.a_tlatmax_g=unifrnd(a_tlatmax_min_k,a_tlatmax_max,1,NMC);
    draws.e_ref=zeros(3,NMC);
    for k=1:NMC
        v=randn(3,1); v=v/norm(v);
        while abs(dot(v,u_target))>0.95, v=randn(3,1); v=v/norm(v); end
        draws.e_ref(:,k)=v;
    end
    draws.r_trigger=unifrnd(r_trigger_min,r_trigger_max,1,NMC);
    draws.r_release=draws.r_trigger+unifrnd(r_release_offset_min,r_release_offset_max,1,NMC);
    draws.t_active_min=unifrnd(t_active_min_lo,t_active_min_hi,1,NMC);
    draws.t_active_max=unifrnd(t_active_max_lo,t_active_max_hi,1,NMC);
    draws.t_active_max=max(draws.t_active_max,draws.t_active_min+1);
    draws.only_once=rand(1,NMC)>0.5;
    draws.lambda=unifrnd(lambda_min,lambda_max,1,NMC);
    draws.sign0=2*(rand(1,NMC)>0.5)-1;
    % Tiempos relativos desde t_activate usando build_bangbang_data
    % La ventana relativa es [0, t_active_max]
    % Se garantiza al menos una reversion: sin ella el dron vuela en linea
    % recta sin maniobrar, perdiendo el caracter diferencial de la familia.
    draws.reversion_rel=cell(1,NMC);
    for k=1:NMC
        bb=build_bangbang_data(0,draws.t_active_max(k),draws.lambda(k),draws.sign0(k));
        if isempty(bb.t_switch_relative)
            bb.t_switch=draws.t_active_max(k)/2;
            bb.t_switch_relative=draws.t_active_max(k)/2;
        end
        draws.reversion_rel{k}=bb.t_switch_relative; % tiempos RELATIVOS
    end
    draws_store.(eid)=draws;

    for i_ley=1:n_leyes
        ley=leyes_guiado{i_ley}; lf=ley2field(ley);
        for k=1:NMC
            if mod(k,25)==0 || k==1 || k==NMC
                fprintf('  [%s | %s] Iteracion %d / %d\n',eid,ley,k,NMC);
            end
            s=s_base;
            s.a_max_g=esc.a_max_g;
            s.m_elevacion_err_deg=draws.m_elevacion_err_deg(k);
            s.m_azimut_err_deg=draws.m_azimut_err_deg(k);
            s.t_elevacion_err_deg=0; s.t_azimut_err_deg=0;
            s.t_pos0=t_pos0; s.t_vel0=V_drone*u_target;
            [s.m_vel0,~,~,~]=triangulo_colision_v_m0_etiquetado_validez_lead( ...
                s.t_pos0,s.m_pos0,s.t_vel0,esc.V_M,false);
            tp=target_base;
            tp.drone_a_t_lat_max_g=draws.a_tlatmax_g(k);
            tp.e_ref=draws.e_ref(:,k);
            tp.sign0=draws.sign0(k);
            tp.drone_reactive_reversion_relative_time=draws.reversion_rel{k};
            tp.reactive.r_trigger=draws.r_trigger(k);
            tp.reactive.r_release=draws.r_release(k);
            tp.reactive.t_active_min=draws.t_active_min(k);
            tp.reactive.t_active_max=draws.t_active_max(k);
            tp.reactive.only_once=draws.only_once(k);
            s.target_parameters=tp;
            gp=guidance_base; gp.N_PROGRAMADO=esc.N;
            gp=configurar_ley(gp,ley);
            s.guidance_parameters=gp;
            sim=sim_3d(s);
            a_act_n=vecnorm(sim.a_act); a_cmd_n=vecnorm(sim.a_cmd);
            res.(eid).(lf).miss_distance(k)=sim.miss_distance;
            res.(eid).(lf).impact(k)=sim.impact;
            res.(eid).(lf).impact_time(k)=sim.impact_time;
            res.(eid).(lf).a_act_max_g(k)=max(a_act_n,[],'omitnan')/9.81;
            res.(eid).(lf).a_act_rms_g(k)=sqrt(mean(a_act_n.^2,'omitnan'))/9.81;
            res.(eid).(lf).a_max_cmd_g(k)=max(a_cmd_n,[],'omitnan')/9.81;
            res.(eid).(lf).a_rms_cmd_g(k)=sqrt(mean(a_cmd_n.^2,'omitnan'))/9.81;
            res.(eid).(lf).tf(k)=sim.impact_time;
            if size(sim.a_act,2)>=2
                res.(eid).(lf).jerk_max_g(k)=max(vecnorm(diff(sim.a_act,1,2)),[],'omitnan')/s.dt/9.81;
            end
            res.(eid).(lf).J_g2s(k)=sum(a_act_n.^2)*s.dt/9.81^2;
        end
    end
end

stats=struct();
for i_esc=1:n_esc
    eid=escenarios(i_esc).id; stats.(eid)=struct();
    for i_ley=1:n_leyes
        lf=ley2field(leyes_guiado{i_ley}); r=res.(eid).(lf); st=struct();
        st.P_intercept=mean(r.impact)*100;
        miss_fail=r.miss_distance(~r.impact);
        st.miss_mean_miss=mean(miss_fail,'omitnan');
        st.miss_std_miss=std(miss_fail,'omitnan');
        st.miss_p95_miss=prctile(miss_fail,95);
        st.miss_median_miss=median(miss_fail,'omitnan');
        st.amax_mean=mean(r.a_act_max_g,'omitnan');
        st.amax_p95=prctile(r.a_act_max_g,95);
        st.arms_mean=mean(r.a_act_rms_g,'omitnan');
        stats.(eid).(lf)=st;
    end
end

for i_esc=1:n_esc
    eid=escenarios(i_esc).id; esc=escenarios(i_esc);
    fprintf('\n--- %s | V_M=%g m/s | a_max=%g g | N=%d ---\n', ...
        eid,esc.V_M,esc.a_max_g,esc.N);
    ley_col={}; mm=nan(n_leyes,1); ms=nan(n_leyes,1); mp=nan(n_leyes,1);
    pc=nan(n_leyes,1); ac=nan(n_leyes,1); ar=nan(n_leyes,1);
    for i_ley=1:n_leyes
        lf=ley2field(leyes_guiado{i_ley}); st=stats.(eid).(lf);
        ley_col{end+1,1}=leyes_guiado{i_ley};
        mm(i_ley)=st.miss_mean_miss; ms(i_ley)=st.miss_std_miss;
        mp(i_ley)=st.miss_p95_miss; pc(i_ley)=st.P_intercept;
        ac(i_ley)=st.amax_mean; ar(i_ley)=st.arms_mean;
    end
    T=table(ley_col,mm,ms,mp,pc,ac,ar,'VariableNames', ...
        {'ley','miss_mean_miss_m','miss_std_miss_m','miss_p95_miss_m','P_intercept_pct','amax_mean_g','arms_mean_g'});
    disp(T)
end

nombre_archivo='Bloque_Drones_MC_REACTIVE_REVERSION.mat';
save(fullfile(ruta_guardado,nombre_archivo), ...
    'res','stats','draws_store','escenarios','leyes_guiado', ...
    'NMC','sigma_err_deg','semilla_base','V_drone','a_drone_max_g', ...
    'a_tlat_min_ratio','crossing_angle_deg','R0', ...
    'r_trigger_min','r_trigger_max','r_release_offset_min','r_release_offset_max', ...
    't_active_min_lo','t_active_min_hi','t_active_max_lo','t_active_max_hi', ...
    'lambda_min','lambda_max','u_target_TOWARD','s_base','target_base','guidance_base','-v7.3');
fprintf('\nGuardado: %s\n',nombre_archivo);

function fname=ley2field(ley_str)
    fname=strrep(ley_str,' ','_');
    fname=strrep(fname,'-','_');
    fname=strrep(fname,'.','_');
end
function gp=configurar_ley(gp,ley)
    switch ley
        case 'TPN', gp.law_type='TPN';
        case 'PPN', gp.law_type='PPN';
        case 'APN', gp.law_type='APN';
        otherwise,  warning('Ley desconocida: %s',ley);
    end
end
