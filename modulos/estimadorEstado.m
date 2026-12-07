% MÓDULO ESTIMADOR · P5 (EKF del profesor, sin cambios)
% [est, mem] = estimadorEstado(med, u, p, mem, dt)
% NUEVO: al final, pasa las medidas de conos a los controladores, como ya pasa est.r.
function [est, mem] = estimadorEstado(med, u, p, mem, dt)
    % xh = [X; Y; psi; vx] estado estimado
    % mem va a guardar xh y la covarianza P
    
    % 1- ESTIMACIÓN ANTERIOR
    xh = mem.xh; % estado estimado en el paso anterior
    P = mem.P; % covarianza: cuánta incertidumbre tiene esa estimación
    X = xh(1); Y = xh(2); psi = xh(3); vx = xh(4);  % separa el estado en sus 4 componentes
    
    % 2- PREDICCIÓN CON LA IMU
    r_med = med.gyro; % velocidad de giro medida
    ax_med = med.acc; % aceleración longitudinal medida
    xh_pred = [X + vx*cos(psi)*dt; 
               Y + vx*sin(psi)*dt;
               psi + r_med*dt;
               vx + ax_med*dt];
               % el coche avanza vx·dt en la dirección psi, gira r·dt y acelera ax·dt
    
    % 2.1 - JACOBIANO F
    F = [1, 0, -vx*sin(psi)*dt, cos(psi)*dt;
         0, 1, vx*cos(psi)*dt, sin(psi)*dt;
         0, 0, 1, 0;
         0, 0, 0, 1];
         % F: derivadas del modelo de predicción respecto al estado (así el EKF linealiza el modelo)
    % propagar la covarianza
    P_pred = F*P*F.' + p.Q; 
    
    % 3 - CORRECIÓN CON GPS
    if med.hay_gps
        z = [med.gps_X; med.gps_Y]; % medida de posición

        % Actualizar por Kalman
        H = [1 0 0 0; 0 1 0 0]; % matriz de observación para el GPS
        y = z - H*xh_pred; % innovación 
        S = H*P_pred*H.' + p.R; % covarianza de la innovación
        K = P_pred*H.'/S; % ganancia de Kalman
        xh = xh_pred + K*y; % estado corregido! 
        P = (eye(4)-K*H)*P_pred; % covarianza corregida! 
    else
        xh = xh_pred; P=P_pred; % sin GPS, únicamente predicción
    end

    mem.xh = xh; mem.P = P; % guarda la estimación y su covarianza para el paso siguiente

    % Reempaqueto la info con la forma que esperan los controladores
    est.X = xh(1);  % posición X estimada
    est.Y = xh(2);  % posición Y estimada
    est.psi = xh(3); % rumbo estimado
    est.vx = xh(4); % velocidad estimada
    est.vy = 0; % el EKF no estima vy: se pone a 0
    est.r = med.gyro; % velocidad de giro: la del giróscopo, tal cual
    est.hay_gps = med.hay_gps; % NUEVO: si en este paso ha llegado GPS (lo usa el perfil de velocidad)

    % NUEVO (profundización): si sensores mide conos, sus medidas pasan tal
    % cual a los controladores, como el giróscopo. Si no los mide, est no
    % lleva estos campos (y controlLateral usa el modo de la ficha).
    if isfield(med, 'hay_conos') % ¿sensores ha mandado el campo de conos?
        est.hay_conos = med.hay_conos; % copia si en este paso hay medida
        if med.hay_conos % si la hay
            est.conos_izq = med.conos_izq;  est.conos_der = med.conos_der; % copia los conos medidos
        end
    end
end
