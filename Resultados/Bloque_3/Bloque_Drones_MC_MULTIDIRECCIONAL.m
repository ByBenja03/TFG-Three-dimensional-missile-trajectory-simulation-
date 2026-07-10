close all; clear;

% =========================================================================
% BLOQUE DRONES — Extraccion Monte Carlo: DRONE_STOP_AND_GO MULTIDIRECCIONAL
%
% Dron que alterna paradas y movimiento en N direcciones aleatorias
% (N sorteado en [4,8], no colineales entre si, orden aleatorio).
% =========================================================================

NMC=300;
sigma_err_deg=3.0; semilla_base=42;
V_drone=50; a_drone_max_g=3.0; a_tlat_min_ratio=0.5;
crossing_angle_deg=30; R0=1500;
ruta_guardado='D:\ResultadosTFG';

% Rangos sorteo multidireccional
t_inicio_min=0.5; t_inicio_max=3.0;
dur_stop_min=0.5; dur_stop_max=2.0;
dur_go_min=1.0;   dur_go_max=4.0;
n_ciclos_min=3;   n_ciclos_max=8;
n_dirs_min=3;     n_dirs_max=6;      % num direcciones por realizacion
colineal_umbral=0.7;                 % rechazo si |dot|>umbral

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
target_base.target_type='DRONE_STOP_AND_GO';
target_base.v_drone_max=V_drone;
target_base.drone_stop_and_go.mode='MULTIDIRECCIONAL';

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
    draws.t_inicio=unifrnd(t_inicio_min,t_inicio_max,1,NMC);
    draws.dur_stop=unifrnd(dur_stop_min,dur_stop_max,1,NMC);
    draws.dur_go=unifrnd(dur_go_min,dur_go_max,1,NMC);
    draws.n_ciclos=randi([n_ciclos_min,n_ciclos_max],1,NMC);
    draws.stop_intervals=cell(1,NMC);
    draws.e_dirs=cell(1,NMC);  % matriz 3xN_dirs en orden aleatorio

    for k=1:NMC
        % Construir stop_intervals
        t_cur=draws.t_inicio(k);
        intervals=zeros(draws.n_ciclos(k),2);
        for ic=1:draws.n_ciclos(k)
            t_stop_start=t_cur+draws.dur_go(k);
            t_stop_end=t_stop_start+draws.dur_stop(k);
            intervals(ic,:)=[t_stop_start, t_stop_end];
            t_cur=t_stop_end;
        end
        draws.stop_intervals{k}=intervals;

        % Construir N_dirs direcciones aleatorias con separacion minima entre
        % ellas. Se rechaza unicamente por colinealidad positiva (dot > umbral),
        % permitiendo direcciones antiparalelas (dot < -umbral) ya que invertir
        % el sentido de movimiento es una maniobra valida en MULTIDIRECCIONAL.
        n_dirs=randi([n_dirs_min, n_dirs_max]);
        dirs=zeros(3,n_dirs);
        i_dir=1;
        while i_dir<=n_dirs
            v=randn(3,1); v=v/norm(v);
            colineal=false;
            for j=1:i_dir-1
                if dot(v,dirs(:,j))>colineal_umbral
                    colineal=true; break;
                end
            end
            if ~colineal
                dirs(:,i_dir)=v;
                i_dir=i_dir+1;
            end
        end
        % Orden aleatorio de las direcciones
        orden=randperm(n_dirs);
        draws.e_dirs{k}=dirs(:,orden);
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
            tp.drone_stop_and_go.stop_intervals=draws.stop_intervals{k};
            tp.drone_stop_and_go.e_dirs=draws.e_dirs{k};
            tp.t_on=draws.t_inicio(k);
            tp.t_off=draws.stop_intervals{k}(end,2)+1;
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

nombre_archivo='Bloque_Drones_MC_MULTIDIRECCIONAL.mat';
save(fullfile(ruta_guardado,nombre_archivo), ...
    'res','stats','draws_store','escenarios','leyes_guiado', ...
    'NMC','sigma_err_deg','semilla_base','V_drone','a_drone_max_g', ...
    'a_tlat_min_ratio','crossing_angle_deg','R0', ...
    't_inicio_min','t_inicio_max','dur_stop_min','dur_stop_max', ...
    'dur_go_min','dur_go_max','n_ciclos_min','n_ciclos_max', ...
    'n_dirs_min','n_dirs_max','colineal_umbral', ...
    'u_target_TOWARD','s_base','target_base','guidance_base','-v7.3');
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
