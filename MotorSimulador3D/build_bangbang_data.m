function bb_data = build_bangbang_data(t_on, t_off, lambda, sign0)

% Parámetros
T=t_off-t_on;       % ventana de la maniobra, para saber duracion de sacar las conmutaciones de signo
t=0;                  % tiempo relativo desde t_on inicio de maniobra
t_switch_rel=[];  % tiempos relativos de conmutación (con origen en t_on)
if sign0~=1 && sign0~=-1
    if sign0~=0
        sign0=sign(sign0);
    else
        warning('Signo inicial 0, se fija +1 por defecto')
        sign0=1;
    end
end

while true
    % Se generar incremento exponencial
    U=rand;                    % random entre (0 1)
    dt=-log(U)/lambda;       

    t=t+dt;

    if t>=T
        break
    end

    t_switch_rel(end+1,1)=t;
end

% Se pasa al tiempo de la ventana de maniobra abo
t_switch=t_on+t_switch_rel;

% Construir struct de datos
bb_data.t_switch=t_switch;     % vector columna de tiempos de conmutación
bb_data.sign0=sign0;        
bb_data.lambda=lambda;
bb_data.t_on=t_on;
bb_data.t_off=t_off;
bb_data.t_switch_relative=t_switch_rel;

end