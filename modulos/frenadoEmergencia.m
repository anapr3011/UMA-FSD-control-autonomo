% MÓDULO EMERGENCIA · P5 (sin cambios respecto a P5 resuelta)
% [stop, mem] = frenadoEmergencia(est, obst, p, mem)
function [stop, mem] = frenadoEmergencia(est, obst, p, mem)
    % cálcular ttc
    dx = obst.X - est.X;
    dy = obst.Y - est.Y;
    rango = hypot(dx,dy); % distancia al obstáculo

    % ¿está el obstáculo en el sentido de la marcha?
    delante = (cos(est.psi)*dx + sin(est.psi)*dy) > 0; % TRUE | FALSE

    v_cierre = est.vx; 

    if delante && v_cierre >0.1
        ttc = rango/v_cierre;
    else 
        ttc = inf;
    end

    disparo = delante && (ttc < p.ttc_umbral); % ¿me voy a comer el obstáculo? TRUE | FALSE
    mem.latched = mem.latched || disparo; % una vez activado el AEB, mantenerlo activado
    stop = mem.latched;
end
