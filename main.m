%% PROYECTO · Sistemas de Control de Vehículos · Formula Student Driverless
% Script central del gemelo digital. Llama a los módulos de cada práctica,
% que están en la carpeta "modulos" con los mismos nombres y argumentos que
% en las prácticas:
%   pasoDinamico         (P1 + P2)   z_next = pasoDinamico(z, u, p, dt)
%   controlLongitudinal  (P1 - P3)   [Fx, mem] = controlLongitudinal(est, ref, p, mem)
%   controlLateral       (P4)        [delta, mem] = controlLateral(est, path, p, mem)
%   sensores             (P5)        med = sensores(z, u, p, k)
%   estimadorEstado      (P5)        [est, mem] = estimadorEstado(med, u, p, mem, dt)
%   frenadoEmergencia    (P5)        [stop, mem] = frenadoEmergencia(est, obst, p, mem)
%
% Profundización: Pure Pursuit frente a Stanley, con la línea central completa
% o con percepción local de conos. Ver README.md.

clear; close all; clc;
raiz = fileparts(mfilename('fullpath'));
addpath(fullfile(raiz, 'modulos'), fullfile(raiz, 'utilidades'));
rng(1);

%% 1) Parámetros del vehículo, controladores, sensores y EKF (P5 resuelta, sin cambios)
p = struct();
p.m    = 230;      p.g   = 9.81;   p.rho = 1.225;  p.Cd = 1.0;  p.Af = 1.1;
p.fr   = 0.022;
p.Fx_drive_max = 2500;  p.Fx_brake_max = 5000;  p.theta = 0;
p.mu_t = 1.5;      p.mu_d = 0.95*p.mu_t;
p.ld   = 0.765;    p.lt  = 0.765;  p.Iz = 130;  p.Cad = 35000;  p.Cat = 50000;
% control longitudinal (P3)
p.d0 = 6;  p.h = 1.5;  p.Kv = 1.5;  p.Kg = 0.4;  p.Kd = 1.0;  p.jerk_max = 30;
% control lateral (P4)
p.Ld0 = 2.0;  p.kLd = 0.3;  p.delta_max = 0.5;
% sensores (P5)
p.gps_sigma = 0.5;  p.acc_sigma = 0.2;  p.gyro_sigma = 0.01;
p.gps_cada = 25;    p.gps_corte = [];   p.gyro_bias = 0;
% EKF (P5)
p.Q = diag([0.02, 0.02, 0.005, 0.10].^2);
p.R = diag([p.gps_sigma, p.gps_sigma].^2);
% frenado de emergencia (P5)
p.ttc_umbral = 2.0;
% simulación
p.v_set = 8;  p.dt = 0.002;
p_P5 = p;          % copia con solo los parámetros de P5 (para la comprobación del apartado 6)

%% 2) Parámetros de la PROFUNDIZACIÓN (NUEVOS)
p.ley    = 'pp';         % ley lateral: 'pp' (Pure Pursuit) | 'stanley'
p.local  = true;         % false = línea central completa | true = línea del sensor de conos
p.k_st   = 2.5;          % Stanley: ganancia del error lateral [1/s]
p.k_soft = 1.0;          % Stanley: evita dividir por ~0 a baja velocidad [m/s]
p.k_ff   = 0;            % Stanley: 1 = añade prealimentación de curvatura (para curvas rápidas)
p.k_base = 2.5;          % Stanley: distancia sobre la que se mide la curvatura [m]
% Sensor de conos
p.sens.rango   = 12;          % alcance [m]
p.sens.fov     = 120*pi/180;  % campo de visión total [rad]
p.sens.pdet    = 0.9;         % probabilidad de detectar un cono visible
p.sens.sig_d   = 0.10;        % ruido en distancia [m]
p.sens.sig_ang = 1*pi/180;    % ruido en ángulo [rad]
p.sens.dt      = 0.05;        % periodo del sensor [s] (20 Hz)
p.sens.sep     = 3.5;         % separación entre conos [m]
p.sens.ancho   = 3.0;         % ancho de pista [m]
p.sens.desde   = 'real';      % 'real' = mide desde la posición real (en sensores)
                              % 'estimado' = como dice la ficha (dentro de controlLateral)
p.sens.odo     = true;        % true = la línea local se guarda y se sigue con odometría (sin GPS)
% Reconstrucción de la línea central local (Delaunay)
p.sens.lmax  = 2.0;   p.sens.salto = 5.0;   p.sens.suav = 3;   p.sens.ds = 0.5;   p.sens.cola = 6.0;
% Perfil de velocidad (opcional; es otra vía de la lista: consultar al profesor)
p.vp.modo = 'completo';  % 'no' = velocidad constante v_set | 'completo' = perfil con toda la pista
p.vp.v_top = 25;  p.vp.a_lat = 12;  p.vp.a_fren = 8;  p.vp.a_acel = 6;
p.vp.t_prev = 0.6;       % anticipación [s]: el ACC (jerk limitado) necesita empezar a frenar antes

%% 3) Pista
ancho = 3.0;
[centro, cono_izq, cono_der] = generarPista(ancho);
paso = max(1, round(p.sens.sep / mean(hypot(diff(centro(:,1)), diff(centro(:,2))))));
p.sens.ci = cono_izq(1:paso:end, :);     % conos reales que "ve" el sensor
p.sens.cd = cono_der(1:paso:end, :);
p.path    = centro;                      % para el perfil de velocidad
dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
z0   = [centro(1,1); centro(1,2); dir0; p.v_set*0.5; 0; 0];

%% 4) Una vuelta de Autocross (E3) con la configuración elegida
p.estimador = true;
hist = simularVuelta(z0, p, centro, p.dt);
fprintf('VUELTA E3 · ley = %s | local = %d | sensor desde = %s | odometría = %d | perfil = %s\n', ...
        p.ley, p.local, p.sens.desde, p.sens.odo, p.vp.modo);
fprintf('   error lateral: medio %.2f m | máximo %.2f m\n', mean(abs(hist.ect)), max(abs(hist.ect)));
fprintf('   error del EKF: medio %.2f m | máximo %.2f m\n', mean(hist.err_est), max(hist.err_est));
if hist.fin && max(abs(hist.ect)) < 1.5
    fprintf('   OK: vuelta completa en %.1f s sin salir del carril.\n', hist.t(end));
else
    fprintf('   ¡Se sale del carril o no completa la vuelta!\n');
end

figure('Name', 'Vuelta E3', 'Color', 'w', 'Position', [60 60 1300 520]);
subplot(1,2,1); hold on; axis equal; grid on;
  plot(p.sens.ci(:,1), p.sens.ci(:,2), 'o', 'Color', [0 .3 .8], 'MarkerSize', 3);
  plot(p.sens.cd(:,1), p.sens.cd(:,2), 'o', 'Color', [.9 .8 0], 'MarkerSize', 3);
  plot(hist.X, hist.Y, 'r-', 'LineWidth', 1.4);
  legend('conos izq', 'conos der', 'trayectoria real', 'Location', 'best');
  title('Trayectoria'); xlabel('X [m]'); ylabel('Y [m]');
subplot(1,2,2); hold on; grid on;
  plot(hist.t, hist.ect, 'r', 'LineWidth', 1.2);
  plot(hist.t, hist.err_est, 'm', 'LineWidth', 1.0);
  plot(hist.t([1 end]), [1.5 1.5], 'k--');  plot(hist.t([1 end]), [-1.5 -1.5], 'k--');
  legend('error lateral real', 'error del EKF', 'borde del carril', 'Location', 'best');
  xlabel('t [s]'); ylabel('[m]'); title('Errores');

%% 5) Comparación rápida: Pure Pursuit frente a Stanley, línea completa frente a local
fprintf('\nCOMPARACIÓN (con EKF, 8 m/s, una semilla)\n');
fprintf('%-13s %-26s %10s %10s %8s\n', 'Ley', 'Referencia', '|e| medio', '|e| max', 'vuelta');
leyes = {'pp', 'stanley'};  nombres = {'Pure Pursuit', 'Stanley'};
for il = 1:2
    for loc = [false true]
        q = p;  q.ley = leyes{il};  q.local = loc;  q.vp.modo = 'no'; % a 8 m/s constantes, para comparar las leyes en igualdad (con el perfil, Stanley sin prealimentación se sale)
        rng(1);  h = simularVuelta(z0, q, centro, q.dt);
        if loc, ref_txt = 'local + odometría'; else, ref_txt = 'línea central completa'; end
        fprintf('%-13s %-26s %8.2f m %8.2f m %6.1f s\n', nombres{il}, ref_txt, ...
                mean(abs(h.ect)), max(abs(h.ect)), h.t(end));
    end
end

%% 6) Comprobación: nuestros módulos dentro del simulador de P5 (simularE4, sin cambios)
idx_obs = round(size(centro,1)*0.35);
obst.X = centro(idx_obs,1);  obst.Y = centro(idx_obs,2);
fprintf('\nCOMPROBACIÓN con simularE4 de P5 (obstáculo a %.0f m)\n', hypot(obst.X-centro(1,1), obst.Y-centro(1,2)));
casos = {'p de P5 (como el main del profesor)', p_P5;  'parámetros de la profundización', p};
for c = 1:2
    rng(1);
    h4 = simularE4(z0, casos{c,2}, centro, obst, p.dt);
    e4 = hypot(h4.X - h4.Xh, h4.Y - h4.Yh);
    fprintf('   %-36s EKF medio %.2f m | distancia mínima al obstáculo %.1f m', casos{c,1}, mean(e4), min(h4.d_obs));
    if min(h4.d_obs) > 1.5, fprintf('  -> OK\n'); else, fprintf('  -> ¡colisión!\n'); end
end
