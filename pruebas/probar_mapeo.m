function probar_mapeo()
% PRUEBA DEL MODO MAPEO (no forma parte de la entrega).
% Tres vueltas seguidas a la pista de la P4 con el p de la P5, de dos formas:
%   pista dada : el main pasa la línea central completa (como el del profesor)
%   sin pista  : el main solo pone los conos (p.sens.ci, p.sens.cd) y pasa una
%                pista vacía. Vuelta 1 explorando; desde la 2, perfil del mapa.
% Mide el tiempo de cada vuelta, el error lateral máximo respecto a la línea
% central real y el % del tiempo rozando conos (|e| > 0,8 m).
% Resultado en resultados_mapeo.txt.
raiz = fileparts(mfilename('fullpath'));
proy = fullfile(raiz, '..'); % la carpeta del proyecto (pruebas está dentro)
addpath(fullfile(proy, 'modulos'), fullfile(proy, 'utilidades')); % mis módulos y las utilidades
arch = fullfile(raiz, 'resultados_mapeo.txt'); % archivo de resultados, junto a este script
if exist(arch, 'file'), delete(arch); end % se borra el de la vez anterior
diary(arch); % todo lo que se escribe en la ventana de comandos va también al archivo
fprintf('PRUEBA DEL MODO MAPEO · %s\n', datestr(now));
fprintf('3 vueltas a la pista de la P4, p de la P5, 3 semillas. Tiempos de cada vuelta (media).\n\n');

[centro, ci, cd] = generarPista(3.0); % línea central y conos a ±1,5 m
ds = mean(hypot(diff(centro(:,1)), diff(centro(:,2)))); % separación media entre puntos de la pista
paso = max(1, round(3.5/ds)); % un cono cada ~3,5 m, como en sensores
p0 = parametrosP5(); % el p de la P5, sin parámetros nuevos
p0.sens.ci = ci(1:paso:end, :);  p0.sens.cd = cd(1:paso:end, :); % el "mundo": dónde están los conos

% cada caso: nombre, apagón de GPS [inicio fin] en s y sesgo del giróscopo en rad/s
casos = {'GPS normal', [], 0; 'apagón 6-11 s (vuelta 1) + sesgo', [6 11], 0.02; 'apagón 25-30 s (vuelta 2) + sesgo', [25 30], 0.02};
for c = 1:size(casos, 1) % cada caso de GPS
    for modo = {'pista dada', 'sin pista'} % con la pista (main del profesor) y sin ella (modo mapeo)
        T = nan(3, 3);  emax = 0;  roce = 0; % tiempos (semilla x vuelta), error máximo y % de roce
        for sem = 1:3 % 3 semillas: el ruido de los sensores cambia con cada una
            p = p0;  p.gps_corte = casos{c,2};  p.gyro_bias = casos{c,3}; % fallos de este caso
            if strcmp(modo{1}, 'pista dada'), camino = centro; else, camino = zeros(0, 2); end % lo que recibe controlLateral
            rng(sem); % semilla del ruido
            h = simularVueltas(p, centro, camino, 3); % 3 vueltas seguidas
            T(sem, 1:numel(h.tv)) = h.tv;  emax = max(emax, h.emax);  roce = roce + h.roce/3; % se guardan (roce: media de las 3)
        end
        fprintf('%-36s %-10s vueltas: %6.2f  %6.2f  %6.2f s | |e| máx %4.2f m | roce %4.1f %%\n', ...
            casos{c,1}, modo{1}, mean(T(:,1)), mean(T(:,2)), mean(T(:,3)), emax, roce);
    end
end
diary off; % deja de escribir en el archivo
end

% Varias vueltas seguidas. controlLateral recibe 'camino' (la pista o vacía);
% el error y las vueltas se miden con la pista real 'centro'.
function h = simularVueltas(p, centro, camino, nv)
    clear pistaCompartida; % prueba nueva: sin pista ni línea vista de la anterior
    dt = p.dt; % paso de simulación (0,002 s)
    dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1)); % rumbo de salida: hacia el segundo punto
    z = [centro(1,1); centro(1,2); dir0; 4; 0; 0];  u = [0; 0]; % estado real [X Y psi vx vy r]: en la salida a 4 m/s
    mem_e.xh = z(1:4);  mem_e.P = diag([1 1 0.2 1]);  mem_l.Fx_prev = 0;  mem_a.idx = 1; % memorias como en la P5
    ini = false;  dprev = inf;  t0 = 0;  tv = [];  emax = 0;  ntoca = 0; % contadores de vueltas, tiempos y errores
    for k = 1:round(120/dt) % como mucho 120 s
        med = sensores(z, u, p, k); % 1) medidas (GPS, IMU y conos)
        [est, mem_e] = estimadorEstado(med, u, p, mem_e, dt); % 2) EKF de la P5
        ref.v_set = p.v_set;  ref.lead_X = est.X + 1e6;  ref.lead_vx = p.v_set; % sin coche delante
        [Fx, mem_l] = controlLongitudinal(est, ref, p, mem_l); % 3) velocidad (perfil o modo mapeo)
        [delta, mem_a] = controlLateral(est, camino, p, mem_a); % 4) giro (con la pista o vacía)
        u = [Fx; delta]; % entradas al coche
        z = pasoDinamico(z, u, p, dt); % 5) el coche se mueve (modelo de la P2)
        e = errorLateral(z(1), z(2), centro);  emax = max(emax, abs(e));  ntoca = ntoca + (abs(e) > 0.8); % error real y roces
        d = hypot(z(1)-centro(1,1), z(2)-centro(1,2)); % distancia real a la salida
        if d > 10, ini = true; end % ya se ha alejado de la salida
        if ini && d < 3 && d > dprev % acaba de pasar por la salida: vuelta completa
            tv(end+1) = k*dt - t0;  t0 = k*dt;  ini = false; %#ok<AGROW>
            if numel(tv) >= nv, break; end % hechas todas las vueltas
        end
        dprev = d; % para ver en el paso siguiente si se aleja
        if abs(e) > 10, break; end % se ha salido
    end
    h.tv = tv;  h.emax = emax;  h.roce = 100*ntoca/k; % tiempos de vuelta, error máximo y % del tiempo rozando
end

% El p de la P5 (copiado de su main), sin ningún parámetro mío
function p = parametrosP5()
    p = struct();
    p.m = 230; p.g = 9.81; p.rho = 1.225; p.Cd = 1.0; p.Af = 1.1; p.fr = 0.022;
    p.Fx_drive_max = 2500; p.Fx_brake_max = 5000; p.theta = 0;
    p.mu_t = 1.5; p.mu_d = 0.95*p.mu_t; p.ld = 0.765; p.lt = 0.765; p.Iz = 130; p.Cad = 35000; p.Cat = 50000;
    p.d0 = 6; p.h = 1.5; p.Kv = 1.5; p.Kg = 0.4; p.Kd = 1.0; p.jerk_max = 30;
    p.Ld0 = 2.0; p.kLd = 0.3; p.delta_max = 0.5;
    p.gps_sigma = 0.5; p.acc_sigma = 0.2; p.gyro_sigma = 0.01; p.gps_cada = 25; p.gps_corte = []; p.gyro_bias = 0;
    p.Q = diag([0.02, 0.02, 0.005, 0.10].^2); p.R = diag([p.gps_sigma, p.gps_sigma].^2);
    p.ttc_umbral = 2.0; p.v_set = 8; p.dt = 0.002;
end
