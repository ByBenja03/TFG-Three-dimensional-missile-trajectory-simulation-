function v_con_error=v_error_inicial(vel_0,elevacion_err,azimut_err)
%Entrada vel_0 es vector columna, y los errores en radianes al haberlos
%depurado previamente
         L=[cos(elevacion_err)*cos(azimut_err) -sin(azimut_err) cos(azimut_err)*sin(elevacion_err);
            cos(elevacion_err)*sin(azimut_err) cos(azimut_err)  sin(elevacion_err)*sin(azimut_err);
            -sin(elevacion_err)                  0                    cos(elevacion_err)];


         v_con_error=L*(vel_0);

end

