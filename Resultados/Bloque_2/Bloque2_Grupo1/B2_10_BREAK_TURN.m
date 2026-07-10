close all; clear;

% =========================================================================
% BLOQUE 2.10 — Extraccion Monte Carlo: maniobra REACTIVE — BREAK_TURN OUT_OF_PLANE
%
% Break turn fuera del plano del LOS. only_once=true fijo (maniobra de escape).
% r_release con offset mayor: el target necesita mas separacion para sentirse seguro.
% =========================================================================

NMC=200;
sigma_err_deg=3.0; V_M=300; semilla_base=42; a_max_g=10;
a_tlat_min_ratio=0.7;
crossing_angle_deg=30;


% Rangos sorteo especificos REACTIVE
r_trigger_min=500;   r_trigger_max=2500;   % [m] distancia de activacion
r_release_offset_min=500; r_release_offset_max=1000; % [m] offset sobre r_trigger 
t_active_min_lo=1;   t_active_min_hi=5;    % [s] tiempo minimo activa
t_active_max_lo=8;  t_active_max_hi=20;   % [s] tiempo maximo activa (mayor en break turn)
% only_once: Bernoulli(0.5) — puede reactivarse o no

leyes_guiado={'TPN','PPN','APN', ...
    'PRED_VENTANA_CONOCIDA','PRED_ACELERACION_CONGELADA'};
n_leyes=numel(leyes_guiado);

escenarios=struct();
escenarios(1).id='E1'; escenarios(1).geom='AWAY';   escenarios(1).ratio_VT_VM=0.70; escenarios(1).ratio_aT_aM=0.7; escenarios(1).R0=4000; escenarios(1).N=3;
escenarios(2).id='E2'; escenarios(2).geom='AWAY';   escenarios(2).ratio_VT_VM=0.90; escenarios(2).ratio_aT_aM=0.7; escenarios(2).R0=4000; escenarios(2).N=3;
escenarios(3).id='E3'; escenarios(3).geom='TOWARD'; escenarios(3).ratio_VT_VM=0.70; escenarios(3).ratio_aT_aM=0.7; escenarios(3).R0=4000; escenarios(3).N=3;
escenarios(4).id='E4'; escenarios(4).geom='TOWARD'; escenarios(4).ratio_VT_VM=0.90; escenarios(4).ratio_aT_aM=0.7; escenarios(4).R0=4000; escenarios(4).N=3;
n_esc=numel(escenarios);

u_pos_base=[4000;0;2000]/norm([4000;0;2000]);
t_pos0_ref=u_pos_base*4000;
[u_target_AWAY,u_target_TOWARD]=calcular_u_target(t_pos0_ref,crossing_angle_deg);
u_LOS_xy=t_pos0_ref([1 2])/norm(t_pos0_ref([1 2]));
fprintf('Crossing angle AWAY:   %.1f deg\n',rad2deg(acos(dot(u_target_AWAY,[u_LOS_xy;0]))));
fprintf('Crossing angle TOWARD: %.1f deg\n',rad2deg(acos(dot(u_target_TOWARD,[-u_LOS_xy;0]))));

s_base=struct();
s_base.m_pos0=[0;0;0]; s_base.dt=0.01; s_base.Tmax=240;
s_base.a_max_g=a_max_g; s_base.use_actuator=true; s_base.rk4_type='UPDATED';
s_base.r_impact_threshold=5; s_base.min_Vc_for_tgo=5;
s_base.print_summary=false; s_base.tgo_estimacion.type='BASE';

guidance_base=struct();
guidance_base.tgo_factor_protection=10;
guidance_base.predictive_dt_factor=15;

target_base=struct();
target_base.target_type='REACTIVE';
target_base.reactive_type='BREAK_TURN';
target_base.break_turn_mode='OUT_OF_PLANE';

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
    
    V_T=esc.ratio_VT_VM*V_M;
    a_tlatmax_max=esc.ratio_aT_aM*a_max_g;
    a_tlatmax_min_k=a_tlat_min_ratio*a_tlatmax_max;
    t_pos0=u_pos_base*esc.R0;
    if strcmp(esc.geom,'AWAY'), u_target=u_target_AWAY; else, u_target=u_target_TOWARD; end
    rng(semilla_base+i_esc);

    draws=struct();
    draws.m_elevacion_err_deg=sigma_err_deg*randn(1,NMC);
    draws.m_azimut_err_deg=sigma_err_deg*randn(1,NMC);
    draws.a_tlatmax_g=unifrnd(a_tlatmax_min_k,a_tlatmax_max,1,NMC);
    e_ref_draws=zeros(3,NMC);
    for k=1:NMC
        v=randn(3,1); v=v/norm(v);
        while abs(dot(v,u_target))>0.95, v=randn(3,1); v=v/norm(v); end
        e_ref_draws(:,k)=v;
    end
    draws.e_ref=e_ref_draws;
    % --- SORTEO ESPECIFICO REACTIVE STEP ---
    draws.r_trigger=unifrnd(r_trigger_min,r_trigger_max,1,NMC);
    draws.r_release=draws.r_trigger+unifrnd(r_release_offset_min,r_release_offset_max,1,NMC);
    draws.t_active_min=unifrnd(t_active_min_lo,t_active_min_hi,1,NMC);
    draws.t_active_max=unifrnd(t_active_max_lo,t_active_max_hi,1,NMC);
    % Garantizar t_active_max > t_active_min
    draws.t_active_max=max(draws.t_active_max,draws.t_active_min+1);
    % only_once=true fijo: break turn es maniobra de escape definitiva, no se repite
    draws_store.(eid)=draws;

    for i_ley=1:n_leyes
        ley=leyes_guiado{i_ley}; lf=ley2field(ley);
        
        for k=1:NMC
            if mod(k,25)==0 || k==1 || k==NMC
                fprintf('  [%s | %s] Iteración %d / %d\n',eid,ley,k,NMC);
            end
            s=s_base;
            s.m_elevacion_err_deg=draws.m_elevacion_err_deg(k);
            s.m_azimut_err_deg=draws.m_azimut_err_deg(k);
            s.t_elevacion_err_deg=0; s.t_azimut_err_deg=0;
            s.t_pos0=t_pos0; s.t_vel0=V_T*u_target;
            [s.m_vel0,~,~,~]=triangulo_colision_v_m0_etiquetado_validez_lead(s.t_pos0,s.m_pos0,s.t_vel0,V_M,false);
            tp=target_base;
            tp.a_tlatmax_g=draws.a_tlatmax_g(k);
            tp.e_ref=draws.e_ref(:,k);
            tp.reactive.r_trigger=draws.r_trigger(k);
            tp.reactive.r_release=draws.r_release(k);
            tp.reactive.t_active_min=draws.t_active_min(k);
            tp.reactive.t_active_max=draws.t_active_max(k);
            tp.reactive.only_once=true; % siempre true en break turn
            s.target_parameters=tp;
            gp=guidance_base; gp.N_PROGRAMADO=esc.N;
            gp=configurar_ley(gp,ley,struct());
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

umbral=s_base.r_impact_threshold; stats=struct();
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
    fprintf('\n--- %s | %s | VT/VM=%.2f | aT/aM=%.1f | R0=%g | N=%d ---\n', ...
        eid,esc.geom,esc.ratio_VT_VM,esc.ratio_aT_aM,esc.R0,esc.N);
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

nombre_archivo='Bloque2_MC_BREAK_TURN_OUTPLANE.mat';
save(fullfile(ruta_guardado,nombre_archivo), ...
    'res','stats','draws_store','escenarios','leyes_guiado', ...
    'NMC','sigma_err_deg','semilla_base','V_M','a_max_g', ...
    'r_trigger_min','r_trigger_max','r_release_offset_min','r_release_offset_max', ...
    't_active_min_lo','t_active_min_hi','t_active_max_lo','t_active_max_hi', ...
    'a_tlat_min_ratio','crossing_angle_deg', ...
    'u_target_AWAY','u_target_TOWARD', ...
    's_base','target_base','guidance_base','-v7.3');
fprintf('\nGuardado: %s\n',nombre_archivo);

function fname=ley2field(ley_str)
    fname=strrep(ley_str,' ','_');
    fname=strrep(fname,'-','_');
    fname=strrep(fname,'.','_');
end
function gp=configurar_ley(gp,ley,sup)
    switch ley
        case 'TPN',  gp.law_type='TPN';
        case 'PPN',  gp.law_type='PPN';
        case 'APN',  gp.law_type='APN';
        case 'PRED_VENTANA_CONOCIDA'
            gp.law_type='PREDICTIVE_GUIDANCE';
            gp.predictive_variant='VENTANA_CONOCIDA';
        case 'PRED_INICIO_CONOCIDO'
            gp.law_type='PREDICTIVE_GUIDANCE';
            gp.predictive_variant='INICIO_CONOCIDO';
        case 'PRED_ACELERACION_CONGELADA'
            gp.law_type='PREDICTIVE_GUIDANCE';
            gp.predictive_variant='ACELERACION_CONGELADA';
        case 'PRED_MANIOBRA_SUPUESTA'
            gp.law_type='PREDICTIVE_GUIDANCE';
            gp.predictive_variant='MANIOBRA_SUPUESTA';
            gp.suposicion_maniobra=sup.suposicion_maniobra;
            gp.suposicion_maniobra_ventana=sup.suposicion_maniobra_ventana;
            % e_ref supuesto (real o fijo segun familia, pasado via sup)
            if isfield(sup,'suposicion_e_ref')
                gp.suposicion_e_ref=sup.suposicion_e_ref;
            end
            % Parametros de maniobra periodica supuesta
            if strcmpi(sup.suposicion_maniobra,'PERIODIC')
                gp.suposicion_periodic_type=sup.suposicion_periodic_type;
                gp.suposicion_maniobra_periodica_parameters.omegaHz=sup.suposicion_omegaHz;
                gp.suposicion_maniobra_periodica_parameters.phideg=sup.suposicion_phideg;
                if isfield(sup,'suposicion_e_ref')
                    gp.suposicion_maniobra_periodica_parameters.e_ref=sup.suposicion_e_ref;
                end
            end
        case 'WEAVE', gp.law_type='WEAVE';
        otherwise,   warning('Ley desconocida: %s',ley);
    end
end
