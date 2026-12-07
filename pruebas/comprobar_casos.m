function comprobar_casos()
% BATERÍA DE COMPROBACIONES (no forma parte de la entrega).
% Simula muchos casos con mis módulos de dos formas:
%   PROF = como el main del profesor: el p de la P5 SIN parámetros nuevos
%   MAIN = como mi main.m (línea de los conos medida desde la pose real, odometría, perfil)
% y comprueba que ninguno falla: que no da error, que completa la prueba y que
% no se sale del carril (|error lateral| < 1,5 m). También cuenta los roces
% (|error| > 0,8 m: el coche mide 1,4 m y los conos están a 1,5 m del centro).
% Resultado en resultados_casos.txt.
raiz = fileparts(mfilename('fullpath'));
proy = fullfile(raiz, '..'); % la carpeta del proyecto (pruebas está dentro)
addpath(fullfile(proy, 'modulos'), fullfile(proy, 'utilidades'));
arch = fullfile(raiz, 'resultados_casos.txt');
if exist(arch, 'file'), delete(arch); end
diary(arch);

p = parametrosP5();
pAntes = p;  pAntes.vp.modo = 'no';  pAntes.local = false;
global NFALLOS NROCES NCASOS
NFALLOS = 0;  NROCES = 0;  NCASOS = 0;
P4 = pista('P4', 240);
fprintf('COMPROBACIÓN DE CASOS · %s\n', datestr(now));
fprintf('OK = sin errores, completa y |e| < 1,5 m | ROCE = algún momento con |e| > 0,8 m\n\n');

fprintf('--- REFERENCIA: modelo base de la P5 ---\n');
prueba('P5 base · autocross P4', P4, pAntes, vuelta(1), 1:3);

fprintf('\n--- COMO EL MAIN DEL PROFESOR (p de P5, sin parámetros nuevos) ---\n');
prueba('PROF · autocross P4, GPS normal', P4, p, vuelta(1), 1:6);
q = p;  q.gps_corte = [6 11];  q.gyro_bias = 0.02;
prueba('PROF · autocross P4, apagón GPS 6-11 s + sesgo giróscopo', P4, q, vuelta(1), 1:6);
q = p;  q.gps_corte = [3 15];
prueba('PROF · autocross P4, apagón GPS largo 3-15 s', P4, q, vuelta(1), 1:6);
q.gyro_bias = 0.02;
prueba('PROF · autocross P4, apagón GPS largo 3-15 s + sesgo giróscopo', P4, q, vuelta(1), 1:6);
q = p;  q.gps_sigma = 1.5;  q.R = diag([1.5 1.5].^2);
prueba('PROF · autocross P4, GPS con ruido de 1,5 m', P4, q, vuelta(1), 1:3);
for nom = {'P4 horario', 'trebol', 'chicanes', 'rinon', 'ovalo'}
    prueba(['PROF · autocross ' nom{1}], pista(nom{1}, 240), p, vuelta(1), 1:3);
end
prueba('PROF · autocross P4, 2 vueltas seguidas', P4, p, vuelta(2), 1:2);
Pr = [P4; P4(1,:)];
prueba('PROF · autocross P4 con el primer punto repetido al final', Pr, p, vuelta(1), 1:2);
prueba('PROF · autocross P4 con pocos puntos (N = 100)', pista('P4', 100), p, vuelta(1), 1:2);
prueba('PROF · autocross P4 con muchos puntos (N = 1000)', pista('P4', 1000), p, vuelta(1), 1:2);
o = vuelta(1);  o.vx0 = 0;
prueba('PROF · autocross P4 saliendo desde parado', P4, p, o, 1:3);
q = p;  q.v_set = 5;   prueba('PROF · autocross P4 con v_set = 5', P4, q, vuelta(1), 1:2);
q = p;  q.v_set = 12;  prueba('PROF · autocross P4 con v_set = 12', P4, q, vuelta(1), 1:2);
recta = [linspace(0, 150, 301)', zeros(301,1)];
o = struct('fin', 'x75', 'tmax', 30, 'lead', [], 'vx0', [], 'nv', 1);
prueba('PROF · aceleración 75 m', recta, p, o, 1:3);
o.vx0 = 0;  prueba('PROF · aceleración 75 m desde parado', recta, p, o, 1:3);
q = p;  q.v_set = 20;  prueba('PROF · aceleración 75 m con v_set = 20', recta, q, o, 1);
% Como la P1: pista de solo 100 m (abierta) -> tiene que pararse antes del final, sin dar la vuelta
recta100 = [linspace(0, 100, 201)', zeros(201,1)];
o = struct('fin', 'parar', 'tmax', 25, 'lead', [], 'vx0', 0, 'nv', 1);
prueba('PROF · aceleración en pista abierta de 100 m: se para al final', recta100, p, o, 1:3);
% Como la P1: al pasar x = 75 m el main pide v_set = 0 (caja de frenada)
o = struct('fin', 'parar', 'tmax', 25, 'lead', [], 'vx0', 0, 'nv', 1, 'vstop', 75);
prueba('PROF · aceleración, v_set = 0 al pasar 75 m (como P1, caja hasta 100 m)', recta, p, o, 1:3);
% Como la P3: est solo con X y vx, coche delante a 30 m, v_set = 25
for vl = [0 5 10]
    pruebaP3(sprintf('PROF · ACC como la P3 (est solo X y vx), coche delante a %d m/s', vl), p, vl);
end
% Cambio de pista sin reiniciar MATLAB (pistaCompartida guarda la anterior)
o = vuelta(1);  o.limpiar = false;
prueba('PROF · P4 y luego trébol sin borrar la pista guardada', pista('trebol', 240), p, o, 1:2);
s = linspace(0, 2*pi, 121)';  s(end) = [];  R = 9.125;
circ = [R*sin(s), R - R*cos(s)];
o = vuelta(2);  o.tmax = 40;
prueba('PROF · skidpad, círculo a izquierdas, 2 vueltas', circ, p, o, 1:3);
prueba('PROF · skidpad, círculo a derechas, 2 vueltas', flipud(circ), p, o, 1:3);
ocho = [R - R*cos(s), R*sin(s); -R + R*cos(s), R*sin(s)];
o = struct('fin', 'tiempo', 'tmax', 12, 'lead', [], 'vx0', [], 'nv', 1);
fprintf('   (informativo) pista en 8: el error se mide al punto más cercano y en el cruce salta de círculo\n');
prueba('P5 base · skidpad en 8, 12 s', ocho, pAntes, o, 1, true);
prueba('PROF · skidpad en 8, 12 s', ocho, p, o, 1, true);
for f = [0.2 0.35 0.5 0.75]
    pruebaE4(sprintf('PROF · emergencia, obstáculo al %d %% de la pista', round(100*f)), P4, p, f, 1:2);
end
for vl = [4 6 10]
    for s0 = [15 40]
        o = struct('fin', 'tiempo', 'tmax', 25, 'lead', struct('s0', s0, 'v', vl), 'vx0', [], 'nv', 1);
        prueba(sprintf('PROF · ADAS, coche delante a %d m/s, a %d m', vl, s0), P4, p, o, 1);
    end
end

fprintf('\n--- COMO MI main.m (conos desde la pose real con p.sens.ci, odometría, perfil) ---\n');
prueba('MAIN · Pure Pursuit, línea de los conos', P4, configMain(p, P4), vuelta(1), 1:3);
q = configMain(p, P4);  q.gps_corte = [6 11];  q.gyro_bias = 0.02;
prueba('MAIN · Pure Pursuit, conos, apagón GPS + sesgo', P4, q, vuelta(1), 1:3);
q = configMain(p, P4);  q.local = false;
prueba('MAIN · Pure Pursuit, línea completa', P4, q, vuelta(1), 1:3);
fprintf('   (informativo) Stanley con el perfil de velocidad: no es la configuración por defecto; sirve para ver hasta dónde llega\n');
q = configMain(p, P4);  q.ley = 'stanley';
prueba('MAIN · Stanley + perfil, línea de los conos', P4, q, vuelta(1), 1:3, true);
q.k_ff = 1;  prueba('MAIN · Stanley + perfil + prealimentación, conos', P4, q, vuelta(1), 1:3, true);
q = configMain(p, P4);  q.ley = 'stanley';  q.local = false;
prueba('MAIN · Stanley + perfil, línea completa', P4, q, vuelta(1), 1:3, true);
q.k_ff = 1;  prueba('MAIN · Stanley + perfil + prealimentación, completa', P4, q, vuelta(1), 1:3, true);
q = configMain(p, P4);  q.sens.desde = 'estimado';
prueba('MAIN · Pure Pursuit, conos en modo de la ficha (estimado)', P4, q, vuelta(1), 1:3);
q = configMain(p, P4);  q.vp.modo = 'no';
prueba('MAIN · Pure Pursuit, conos, sin perfil (8 m/s)', P4, q, vuelta(1), 1:3);
q = configMain(p, P4);  q.ley = 'stanley';  q.vp.modo = 'no';
prueba('MAIN · Stanley, conos, sin perfil (8 m/s)', P4, q, vuelta(1), 1:3);
q.local = false;  prueba('MAIN · Stanley, línea completa, sin perfil (8 m/s)', P4, q, vuelta(1), 1:3);
q = configMain(p, P4);  q.local = false;  q.vp.modo = 'no';
prueba('MAIN · Pure Pursuit, línea completa, sin perfil (8 m/s)', P4, q, vuelta(1), 1:3);
pruebaE4('MAIN · emergencia (como el apartado 6 de main.m)', P4, configMain(p, P4), 0.35, 1);

fprintf('\nRESUMEN: %d casos | %d FALLAN | %d con algún roce (|e| > 0,8 m)\n', NCASOS, NFALLOS, NROCES);
diary off;
end

%% ---------------- funciones ----------------
function o = vuelta(n), o = struct('fin', 'vuelta', 'tmax', 60, 'lead', [], 'vx0', [], 'nv', n); end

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

function q = configMain(p, P)   % lo mismo que el apartado 2 y 3 de main.m
    q = p;  q.ley = 'pp';  q.local = true;  q.k_st = 2.5;  q.k_soft = 1.0;  q.k_ff = 0;  q.k_base = 2.5;
    q.sens = struct('rango', 12, 'fov', 120*pi/180, 'pdet', 0.9, 'sig_d', 0.10, 'sig_ang', pi/180, 'dt', 0.05, ...
                    'sep', 3.5, 'ancho', 3.0, 'desde', 'real', 'odo', true, 'lmax', 2.0, 'salto', 5.0, 'suav', 3, 'ds', 0.5, 'cola', 6.0);
    q.vp = struct('modo', 'completo', 'v_top', 25, 'a_lat', 12, 'a_fren', 8, 'a_acel', 6, 't_prev', 0.6);
    dx = gradient(P(:,1));  dy = gradient(P(:,2));  L = hypot(dx, dy);  nx = -dy./L;  ny = dx./L;
    paso = max(1, round(3.5 / mean(hypot(diff(P(:,1)), diff(P(:,2))))));
    q.sens.ci = [P(1:paso:end,1) + 1.5*nx(1:paso:end), P(1:paso:end,2) + 1.5*ny(1:paso:end)];
    q.sens.cd = [P(1:paso:end,1) - 1.5*nx(1:paso:end), P(1:paso:end,2) - 1.5*ny(1:paso:end)];
    q.path = P;
end

function c = pista(nombre, N)
    s = linspace(0, 2*pi, N+1)';  s(end) = [];
    switch nombre
        case 'P4',         c = [40*cos(s), 26*sin(s) + 6*sin(2*s)];
        case 'P4 horario', c = [40*cos(-s), 26*sin(-s) + 6*sin(-2*s)];
        case 'trebol',     r = 30 + 8*cos(3*s);  c = [r.*cos(s), r.*sin(s)];
        case 'chicanes',   c = [45*cos(s), 22*sin(s) + 5*sin(3*s)];
        case 'rinon',      c = [35*cos(s) + 10*cos(2*s), 25*sin(s)];
        case 'ovalo',      c = [45*cos(s), 15*sin(s)];
    end
end

function prueba(nombre, P, p, opc, semillas, informativo)
    global NFALLOS NROCES NCASOS
    if nargin < 6, informativo = false; end
    NCASOS = NCASOS + 1;
    try
        R = zeros(numel(semillas), 5);
        for k = 1:numel(semillas)
            rng(semillas(k));  h = simular(P, p, opc);
            R(k,:) = [h.t, h.emax, h.toca, h.ok, h.dmin];
        end
        ok = all(R(:,4));  roce = any(R(:,3) > 0);
        if ~isempty(opc.lead)
            ok = ok && all(R(:,5) > 2);  extra = sprintf(' | distancia mínima al de delante %.1f m', min(R(:,5)));
        else
            extra = '';
        end
        if informativo, est = 'INFO '; elseif ~ok, est = 'FALLA'; NFALLOS = NFALLOS + 1; elseif roce, est = 'ROCE '; NROCES = NROCES + 1; else, est = 'OK   '; end
        if strcmp(opc.fin, 'parar'), ud = 'm'; else, ud = 's'; end % en las de parar, se escribe dónde se ha parado
        fprintf(['%s %-58s t %6.2f ' ud ' | |e| máx %.2f m | roce %4.1f %% del tiempo | completas %d/%d%s\n'], ...
            est, nombre, mean(R(:,1)), max(R(:,2)), mean(R(:,3)), sum(R(:,4)), numel(semillas), extra);
    catch err
        NFALLOS = NFALLOS + 1;
        fprintf('FALLA %-58s ERROR: %s\n', nombre, err.message);
    end
end

function pruebaE4(nombre, P, p, frac, semillas)
    global NFALLOS NCASOS
    NCASOS = NCASOS + 1;
    try
        io = round(size(P,1)*frac);  obst.X = P(io,1);  obst.Y = P(io,2);
        dir0 = atan2(P(2,2)-P(1,2), P(2,1)-P(1,1));
        z0 = [P(1,1); P(1,2); dir0; p.v_set*0.5; 0; 0];
        d = zeros(size(semillas));  v = d;
        for k = 1:numel(semillas)
            clear pistaCompartida;  rng(semillas(k));
            h = simularE4(z0, p, P, obst, p.dt);  d(k) = min(h.d_obs);  v(k) = max(h.vx);
        end
        if all(d > 1.5), est = 'OK   '; else, est = 'FALLA'; NFALLOS = NFALLOS + 1; end
        fprintf('%s %-58s distancia mínima al obstáculo %5.1f m | v máx %4.1f m/s\n', est, nombre, min(d), max(v));
    catch err
        NFALLOS = NFALLOS + 1;
        fprintf('FALLA %-58s ERROR: %s\n', nombre, err.message);
    end
end

function pruebaP3(nombre, p, vl)
    global NFALLOS NCASOS
    NCASOS = NCASOS + 1;
    try
        q = p;  q.v_set = 25;  dt = q.dt;  z = [0; 0; 0; 0; 0; 0];  xl = 30;  mem.Fx_prev = 0;  gmin = inf;
        for k = 1:round(30/dt)
            est = struct('X', z(1), 'vx', z(4));                 % como simularE4 de la P3: solo X y vx
            ref = struct('v_set', q.v_set, 'lead_X', xl, 'lead_vx', vl);
            [Fx, mem] = controlLongitudinal(est, ref, q, mem);
            z = pasoDinamico(z, [Fx; 0], q, dt);  xl = xl + vl*dt;  gmin = min(gmin, xl - z(1));
        end
        if gmin > 2, est = 'OK   '; else, est = 'FALLA'; NFALLOS = NFALLOS + 1; end
        fprintf('%s %-58s distancia mínima %5.1f m | v final %4.1f m/s\n', est, nombre, gmin, z(4));
    catch err
        NFALLOS = NFALLOS + 1;
        fprintf('FALLA %-58s ERROR: %s\n', nombre, err.message);
    end
end

function h = simular(P, p, opc)
    if ~isfield(opc, 'limpiar') || opc.limpiar, clear pistaCompartida; end
    dt = p.dt;  N = size(P,1);
    cerr = hypot(P(end,1)-P(1,1), P(end,2)-P(1,2)) < 3*median(hypot(diff(P(:,1)), diff(P(:,2))));
    sa = [0; cumsum(hypot(diff([P(:,1); P(1,1)]), diff([P(:,2); P(1,2)])))];
    dir0 = atan2(P(2,2)-P(1,2), P(2,1)-P(1,1));
    v0 = p.v_set*0.5;  if ~isempty(opc.vx0), v0 = opc.vx0; end
    z = [P(1,1); P(1,2); dir0; v0; 0; 0];  u = [0; 0];
    mem_e.xh = z(1:4);  mem_e.P = diag([1 1 0.2 1]);  mem_l.Fx_prev = 0;  mem_a.idx = 1;
    nmax = round(opc.tmax/dt);  ini = false;  fin = false;  nv = 0;  emax = 0;  ntoca = 0;  dmin = inf;  x0 = P(1,1);
    for k = 1:nmax
        t = (k-1)*dt;
        med = sensores(z, u, p, k);
        [est, mem_e] = estimadorEstado(med, u, p, mem_e, dt);
        ref.v_set = p.v_set;
        if isfield(opc, 'vstop') && z(1) - x0 >= opc.vstop, ref.v_set = 0; end % orden de parar, como P1
        if isempty(opc.lead)
            ref.lead_X = est.X + 1e6;  ref.lead_vx = p.v_set;
        else
            [~, i] = min((P(:,1)-z(1)).^2 + (P(:,2)-z(2)).^2);
            gap = mod(opc.lead.s0 + opc.lead.v*t - sa(i) + sa(end)/2, sa(end)) - sa(end)/2;
            ref.lead_X = est.X + gap;  ref.lead_vx = opc.lead.v;  dmin = min(dmin, gap);
        end
        [Fx, mem_l] = controlLongitudinal(est, ref, p, mem_l);
        [delta, mem_a] = controlLateral(est, P, p, mem_a);
        u = [Fx; delta];
        z = pasoDinamico(z, u, p, dt);
        e = errLat(z(1), z(2), P, cerr);  emax = max(emax, abs(e));  ntoca = ntoca + (abs(e) > 0.8);
        switch opc.fin
            case 'vuelta'
                d = hypot(z(1)-P(1,1), z(2)-P(1,2));
                if ~ini && d > 10, ini = true; end
                if ini && d < 2 && k > 100
                    nv = nv + 1;  ini = false;
                    if nv >= opc.nv, fin = true; break; end
                end
            case 'x75'
                if z(1) - x0 >= 75, fin = true; break; end
            case 'parar' % tiene que quedarse parado sin pasarse del final de la pista (o de la caja de frenada de 25 m, como P1)
                xlim = P(end,1);  if isfield(opc, 'vstop'), xlim = x0 + opc.vstop + 25; end
                if z(4) < 0.05 && k*dt > 2, fin = z(1) <= xlim; break; end
                if z(1) > xlim + 5, break; end
        end
        if abs(e) > 10, break; end
    end
    if strcmp(opc.fin, 'tiempo'), fin = true; end
    if strcmp(opc.fin, 'parar'), t = z(1) - x0; end % en las de parar, h.t es dónde se ha parado (m)
    h.t = t;  h.emax = emax;  h.toca = 100*ntoca/k;  h.ok = fin && emax < 1.5;  h.dmin = dmin;
end

function e = errLat(x, y, P, cerrada)
    N = size(P,1);  [~, i] = min((P(:,1)-x).^2 + (P(:,2)-y).^2);
    if cerrada, j = mod(i, N) + 1; else, i = min(i, N-1); j = i + 1; end
    if all(P(j,:) == P(i,:)), j = mod(j, N) + 1; end
    tg = atan2(P(j,2)-P(i,2), P(j,1)-P(i,1));
    e = -sin(tg)*(x-P(i,1)) + cos(tg)*(y-P(i,2));
end
