%% COMPARACIÓN "COMO LO SIMULARÁ EL PROFESOR": ANTES (P5) frente a DESPUÉS (mis módulos)
% No forma parte de la entrega (carpeta pruebas). Sirve para:
%  1) comprobar que mis módulos funcionan con un main como el del profesor,
%     es decir, con el p de la P5 SIN ninguno de mis parámetros nuevos;
%  2) medir cuánto mejora cada prueba;
%  3) renderizar los vídeos para la presentación.
%
% ANTES   = lo que dio el profesor: mismo p de P5 + p.vp.modo = 'no' y p.local = false
%           (velocidad constante de 8 m/s, Pure Pursuit sobre la línea completa).
% DESPUÉS = el p de P5 tal cual: mis módulos usan sus valores por defecto.
%
% Resultados en resultados_profesor.txt y vídeos .mp4 en esta misma carpeta.

function comparar_profesor()
% Es una función para no tocar las variables del espacio de trabajo.
raiz = fileparts(mfilename('fullpath'));
proy = fullfile(raiz, '..'); % la carpeta del proyecto (pruebas está dentro)
addpath(fullfile(proy, 'modulos'), fullfile(proy, 'utilidades'));
if exist(fullfile(raiz, 'resultados_profesor.txt'), 'file'), delete(fullfile(raiz, 'resultados_profesor.txt')); end
diary(fullfile(raiz, 'resultados_profesor.txt'));

%% Parámetros de P5 (copiados de main.m, apartado 1: SIN parámetros nuevos)
p = struct();
p.m    = 230;      p.g   = 9.81;   p.rho = 1.225;  p.Cd = 1.0;  p.Af = 1.1;
p.fr   = 0.022;
p.Fx_drive_max = 2500;  p.Fx_brake_max = 5000;  p.theta = 0;
p.mu_t = 1.5;      p.mu_d = 0.95*p.mu_t;
p.ld   = 0.765;    p.lt  = 0.765;  p.Iz = 130;  p.Cad = 35000;  p.Cat = 50000;
p.d0 = 6;  p.h = 1.5;  p.Kv = 1.5;  p.Kg = 0.4;  p.Kd = 1.0;  p.jerk_max = 30;
p.Ld0 = 2.0;  p.kLd = 0.3;  p.delta_max = 0.5;
p.gps_sigma = 0.5;  p.acc_sigma = 0.2;  p.gyro_sigma = 0.01;
p.gps_cada = 25;    p.gps_corte = [];   p.gyro_bias = 0;
p.Q = diag([0.02, 0.02, 0.005, 0.10].^2);
p.R = diag([p.gps_sigma, p.gps_sigma].^2);
p.ttc_umbral = 2.0;
p.v_set = 8;  p.dt = 0.002;
pDespues = p;                                   % DESPUÉS: el p de P5 tal cual
pAntes   = p;  pAntes.vp.modo = 'no';  pAntes.local = false;   % ANTES: comportamiento de P5
dt = p.dt;

%% Pistas
centro = generarPista(3.0);                                     % autocross de P4/P5
recta  = [linspace(0, 150, 301)', zeros(301,1)];                % aceleración (recta abierta)
s  = linspace(0, 2*pi, 121)';  s(end) = [];  R8 = 9.125;        % skidpad: círculo de 9,125 m (dos vueltas)
ocho = [R8*sin(s), R8 - R8*cos(s)];

opc0 = struct('tmax', 60, 'fin', 'vuelta', 'lead', [], 'cada', 25, 'nv', 1);

fprintf('COMPARACIÓN COMO EL MAIN DEL PROFESOR (EKF de P5, p de P5)\n');
fprintf('ANTES = P5 (8 m/s, Pure Pursuit, línea completa) | DESPUÉS = mis módulos con sus valores por defecto\n\n');

%% 1) Autocross, GPS normal (3 semillas)
fprintf('1) AUTOCROSS, pista de P4, GPS normal (3 semillas)\n');
[HA1, HD1] = compararSemillas(centro, pAntes, pDespues, dt, opc0, 1:3);

%% 2) Autocross con apagón de GPS de 6 a 11 s y giróscopo con sesgo de 0,02 rad/s (3 semillas)
fprintf('\n2) AUTOCROSS con apagón de GPS (6-11 s) + sesgo del giróscopo 0,02 rad/s (3 semillas)\n');
qa = pAntes;   qa.gps_corte = [6 11];  qa.gyro_bias = 0.02;
qd = pDespues; qd.gps_corte = [6 11];  qd.gyro_bias = 0.02;
[HA2, HD2] = compararSemillas(centro, qa, qd, dt, opc0, 1:3);

%% 3) Aceleración: tiempo hasta 75 m
fprintf('\n3) ACELERACIÓN: recta, tiempo hasta 75 m\n');
o = opc0;  o.fin = 'x75';  o.tmax = 30;
rng(1); HA3 = simular(recta, pAntes, dt, o);  rng(1); HD3 = simular(recta, pDespues, dt, o);
fprintf('   ANTES   %5.2f s | v máx %4.1f m/s | |e| máx %.2f m\n', HA3.tfin, HA3.vmax, HA3.emax);
fprintf('   DESPUÉS %5.2f s | v máx %4.1f m/s | |e| máx %.2f m\n', HD3.tfin, HD3.vmax, HD3.emax);

%% 4) Skidpad: un 8 completo
fprintf('\n4) SKIDPAD: dos vueltas a un círculo (R = %.3f m)\n', R8);
o = opc0;  o.nv = 2;  o.tmax = 40;
rng(1); HA4 = simular(ocho, pAntes, dt, o);  rng(1); HD4 = simular(ocho, pDespues, dt, o);
fprintf('   ANTES   %5.2f s | v máx %4.1f m/s | |e| máx %.2f m | completo %d\n', HA4.tfin, HA4.vmax, HA4.emax, HA4.fin);
fprintf('   DESPUÉS %5.2f s | v máx %4.1f m/s | |e| máx %.2f m | completo %d\n', HD4.tfin, HD4.vmax, HD4.emax, HD4.fin);
fprintf('   (ANTES/DESPUÉS con la línea de los conos: %d / %d)\n', HA4.local, HD4.local);

%% 5) Emergencia (simularE4 de P5, sin cambios)
fprintf('\n5) EMERGENCIA con simularE4 de P5 (obstáculo en la pista)\n');
idx_obs = round(size(centro,1)*0.35);  obst.X = centro(idx_obs,1);  obst.Y = centro(idx_obs,2);
dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
z0 = [centro(1,1); centro(1,2); dir0; p.v_set*0.5; 0; 0];
nom = {'ANTES  ', 'DESPUÉS'};  qq = {pAntes, pDespues};
for c = 1:2
    clear pistaCompartida;  rng(1);
    h4 = simularE4(z0, qq{c}, centro, obst, dt);
    fprintf('   %s distancia mínima al obstáculo %5.1f m | v máx %4.1f m/s', nom{c}, min(h4.d_obs), max(h4.vx));
    if min(h4.d_obs) > 1.5, fprintf('  -> OK, sin choque\n'); else, fprintf('  -> ¡CHOQUE!\n'); end
end

%% 6) ADAS: coche delante a 6 m/s, empieza 25 m por delante (v_set = 8)
fprintf('\n6) ADAS (ACC): coche delante a 6 m/s, 25 m por delante, durante 25 s\n');
o = opc0;  o.fin = 'tiempo';  o.tmax = 25;  o.lead = struct('s0', 25, 'v', 6);
rng(1); HA6 = simular(centro, pAntes, dt, o);  rng(1); HD6 = simular(centro, pDespues, dt, o);
fprintf('   ANTES   distancia mínima al de delante %5.1f m | v máx %4.1f m/s\n', HA6.dmin, HA6.vmax);
fprintf('   DESPUÉS distancia mínima al de delante %5.1f m | v máx %4.1f m/s\n', HD6.dmin, HD6.vmax);
diary off;

%% VÍDEOS (semilla 1)
dA = 'Pure Pursuit · línea central completa · 8 m/s constantes';
renderizar([HA1(1), HD1(1)], centro, {dA, 'Pure Pursuit · línea de los conos (Delaunay) + odometría · perfil de velocidad'}, ...
    'Autocross: misma pista, mismo main, el doble de rápido', ...
    'Pista de P4 · EKF de la P5 con GPS normal · p de P5 sin parámetros nuevos', ...
    fullfile(raiz, 'V1_autocross.mp4'), []);
renderizar([HA2(1), HD2(1)], centro, {dA, 'Pure Pursuit · línea de los conos (Delaunay) + odometría · perfil de velocidad'}, ...
    'Fallo de GPS: apagón de 6 a 11 s y giróscopo con sesgo', ...
    'Pista de P4 · EKF de la P5 · ○ = dónde cree el EKF que está el coche', ...
    fullfile(raiz, 'V2_fallo_GPS.mp4'), [6 11]);
renderizar([HA3, HD3], recta, {dA, 'perfil de velocidad: acelera hasta el límite'}, ...
    'Aceleración: 75 m en recta', 'Recta abierta · EKF de la P5 · la línea de los conos no se usa (pista abierta)', ...
    fullfile(raiz, 'V3_aceleracion.mp4'), []);
renderizar([HA4, HD4], ocho, {dA, 'Pure Pursuit · línea de los conos · perfil de velocidad'}, ...
    'Skidpad: dos vueltas al círculo', 'Círculo de 9,1 m de radio · EKF de la P5', ...
    fullfile(raiz, 'V4_skidpad.mp4'), []);
fprintf('\nListo: resultados_profesor.txt y 4 vídeos en %s\n', raiz);

end

%% ======================= FUNCIONES =======================
function [HA, HD] = compararSemillas(P, pA, pD, dt, opc, semillas)
    for k = 1:numel(semillas)
        rng(semillas(k)); HA(k) = simular(P, pA, dt, opc); %#ok<AGROW>
        rng(semillas(k)); HD(k) = simular(P, pD, dt, opc); %#ok<AGROW>
    end
    res = @(H) sprintf('vuelta %5.2f s | |e| máx %.2f m | tiempo con |e|>0,8 m %4.1f %% | vueltas completas sin salir del carril %d/%d', ...
        mean([H.tfin]), max([H.emax]), mean([H.toca]), sum([H.fin] & [H.emax] < 1.5), numel(H));
    fprintf('   ANTES   %s\n', res(HA));
    fprintf('   DESPUÉS %s\n', res(HD));
end

function h = simular(P, p, dt, opc)
% Bucle como el de P5 (sensores -> EKF -> longitudinal -> lateral -> planta),
% guardando un fotograma cada opc.cada pasos para el vídeo.
    clear pistaCompartida;                       % empezar sin pista guardada, como en una ejecución nueva
    N = size(P,1);
    cerr = hypot(P(end,1)-P(1,1), P(end,2)-P(1,2)) < 3*median(hypot(diff(P(:,1)), diff(P(:,2))));
    sa = [0; cumsum(hypot(diff([P(:,1); P(1,1)]), diff([P(:,2); P(1,2)])))];
    dir0 = atan2(P(2,2)-P(1,2), P(2,1)-P(1,1));
    z = [P(1,1); P(1,2); dir0; p.v_set*0.5; 0; 0];  u = [0; 0];
    mem_e.xh = z(1:4);  mem_e.P = diag([1 1 0.2 1]);  mem_l.Fx_prev = 0;  mem_a.idx = 1;
    nmax = round(opc.tmax/dt);  nf = 0;  ini = false;  fin = false;  nv = 0;
    emax = 0;  vmax = 0;  dmin = inf;  ntoca = 0;
    F = struct('t', {}, 'X', {}, 'Y', {}, 'psi', {}, 'vx', {}, 'Xh', {}, 'Yh', {}, 'e', {}, 'linea', {}, 'pose', {});
    for k = 1:nmax
        t = (k-1)*dt;
        med = sensores(z, u, p, k);
        [est, mem_e] = estimadorEstado(med, u, p, mem_e, dt);
        ref.v_set = p.v_set;
        if isempty(opc.lead)
            ref.lead_X = est.X + 1e6;  ref.lead_vx = p.v_set;
        else
            [~, i] = min((P(:,1)-z(1)).^2 + (P(:,2)-z(2)).^2);
            gap = opc.lead.s0 + opc.lead.v*t - sa(i);
            ref.lead_X = est.X + gap;  ref.lead_vx = opc.lead.v;  dmin = min(dmin, gap);
        end
        [Fx, mem_l] = controlLongitudinal(est, ref, p, mem_l);
        [delta, mem_a] = controlLateral(est, P, p, mem_a);
        u = [Fx; delta];
        z = pasoDinamico(z, u, p, dt);
        e = errLat(z(1), z(2), P, cerr);
        emax = max(emax, abs(e));  vmax = max(vmax, z(4));  ntoca = ntoca + (abs(e) > 0.8);
        if mod(k-1, opc.cada) == 0
            nf = nf + 1;
            F(nf).t = t;  F(nf).X = z(1);  F(nf).Y = z(2);  F(nf).psi = z(3);  F(nf).vx = z(4);
            F(nf).Xh = est.X;  F(nf).Yh = est.Y;  F(nf).e = e;
            if isfield(mem_a, 'linea'), F(nf).linea = mem_a.linea; else, F(nf).linea = zeros(0,2); end
            F(nf).pose = mem_a.pose;
        end
        switch opc.fin
            case 'vuelta'
                d = hypot(z(1)-P(1,1), z(2)-P(1,2));
                if ~ini && d > 10, ini = true; end
                if ini && d < 2 && k > 100
                    nv = nv + 1;  ini = false;               % una vuelta más
                    if nv >= opc.nv, fin = true; break; end
                end
            case 'x75'
                if z(1) - P(1,1) >= 75, fin = true; break; end
        end
        if abs(e) > 10, break; end
    end
    h.F = F;  h.tfin = t;  h.fin = fin || strcmp(opc.fin, 'tiempo');  h.emax = emax;  h.vmax = vmax;
    h.dmin = dmin;  h.toca = 100*ntoca/k;  h.local = isfield(mem_a, 'linea');
end

function e = errLat(x, y, P, cerrada)
    N = size(P,1);  [~, i] = min((P(:,1)-x).^2 + (P(:,2)-y).^2);
    if cerrada, j = mod(i, N) + 1; else, i = min(i, N-1); j = i + 1; end
    tg = atan2(P(j,2)-P(i,2), P(j,1)-P(i,1));
    e = -sin(tg)*(x-P(i,1)) + cos(tg)*(y-P(i,2));
end

function renderizar(H, P, desc, titulo, subt, archivo, apagon)
% Vídeo lado a lado: H(1) = ANTES, H(2) = DESPUÉS. Reproducción ×2 (20 fotogramas/s simulados a 40 fps).
    ink = [.08 .09 .11];  panel = [.11 .12 .15];  papel = [.96 .95 .92];  suave = [.62 .65 .69];
    col = {[.37 .66 .88], [.91 .45 .16]};  verde = [.27 .70 .48];  rojo = [.90 .28 .30];
    azul = [.23 .49 .87];  amar = [.91 .77 .28];
    dx = gradient(P(:,1));  dy = gradient(P(:,2));  Ln = hypot(dx, dy);  nx = -dy./Ln;  ny = dx./Ln;
    paso = max(1, round(3.5/median(hypot(diff(P(:,1)), diff(P(:,2))))));
    ci = [P(:,1)+1.5*nx, P(:,2)+1.5*ny];  cd = [P(:,1)-1.5*nx, P(:,2)-1.5*ny];
    ci = ci(1:paso:end,:);  cd = cd(1:paso:end,:);
    fig = figure('Color', ink, 'Units', 'pixels', 'Position', [30 30 1280 720], 'MenuBar', 'none', 'ToolBar', 'none');
    annotation(fig, 'textbox', [.02 .925 .7 .06], 'String', titulo, 'Color', papel, 'FontSize', 18, 'FontWeight', 'bold', 'EdgeColor', 'none', 'VerticalAlignment', 'middle');
    annotation(fig, 'textbox', [.02 .875 .62 .05], 'String', subt, 'Color', suave, 'FontSize', 11, 'EdgeColor', 'none', 'VerticalAlignment', 'middle');
    reloj = annotation(fig, 'textbox', [.78 .925 .2 .06], 'String', '', 'Color', papel, 'FontSize', 16, 'FontName', 'Consolas', 'HorizontalAlignment', 'right', 'EdgeColor', 'none', 'VerticalAlignment', 'middle');
    annotation(fig, 'textbox', [.78 .875 .2 .05], 'String', 'reproducción ×2', 'Color', suave, 'FontSize', 10, 'HorizontalAlignment', 'right', 'EdgeColor', 'none', 'VerticalAlignment', 'middle');
    ban = annotation(fig, 'textbox', [.64 .88 .13 .04], 'String', 'SIN GPS', 'BackgroundColor', col{2}, 'Color', ink, 'FontWeight', 'bold', 'FontSize', 12, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', 'EdgeColor', 'none', 'Visible', 'off');
    etq = {'ANTES · lo que dio el profesor (P5)', 'DESPUÉS · mis módulos'};
    pos = {[.02 .30 .47 .56], [.51 .30 .47 .56]};
    A = cell(1,2);
    for k = 1:2
        ax = axes(fig, 'Position', pos{k}, 'Color', panel, 'XColor', col{k}, 'YColor', col{k}, 'LineWidth', 2, 'XTick', [], 'YTick', [], 'Box', 'on');
        hold(ax, 'on');  axis(ax, 'equal');
        plot(ax, ci(:,1), ci(:,2), 'o', 'MarkerSize', 4, 'MarkerFaceColor', azul, 'MarkerEdgeColor', 'none');
        plot(ax, cd(:,1), cd(:,2), 'o', 'MarkerSize', 4, 'MarkerFaceColor', amar, 'MarkerEdgeColor', 'none');
        if k == 1 || ~H(k).local, plot(ax, P(:,1), P(:,2), '--', 'Color', suave, 'LineWidth', 1); end
        A{k}.fan   = patch(ax, nan, nan, papel, 'FaceAlpha', .08, 'EdgeColor', papel, 'EdgeAlpha', .3);
        A{k}.linea = plot(ax, nan, nan, '-', 'Color', verde, 'LineWidth', 3);
        A{k}.rastro = plot(ax, nan, nan, '-', 'Color', col{k}, 'LineWidth', 2);
        A{k}.fuera = plot(ax, nan, nan, '.', 'Color', rojo, 'MarkerSize', 10);
        A{k}.fant  = plot(ax, nan, nan, 'o', 'MarkerSize', 10, 'MarkerEdgeColor', papel, 'LineWidth', 1.5);
        A{k}.coche = patch(ax, nan, nan, col{k}, 'EdgeColor', papel, 'LineWidth', 1);
        text(ax, .02, .96, etq{k}, 'Units', 'normalized', 'Color', col{k}, 'FontSize', 13, 'FontWeight', 'bold', 'VerticalAlignment', 'top');
        text(ax, .02, .88, desc{k}, 'Units', 'normalized', 'Color', papel, 'FontSize', 9, 'VerticalAlignment', 'top');
        A{k}.estado = text(ax, .98, .04, '', 'Units', 'normalized', 'Color', papel, 'FontSize', 12, 'FontWeight', 'bold', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', 'BackgroundColor', panel);
        A{k}.ax = ax;
        mini = axes(fig, 'Position', [pos{k}(1)+pos{k}(3)*.76, pos{k}(2)+pos{k}(4)*.62, pos{k}(3)*.22, pos{k}(4)*.34], 'Color', ink, 'XTick', [], 'YTick', [], 'XColor', [.25 .27 .3], 'YColor', [.25 .27 .3]);
        hold(mini, 'on');  axis(mini, 'equal');  plot(mini, P(:,1), P(:,2), '-', 'Color', [.4 .42 .45], 'LineWidth', 3);
        A{k}.mr = plot(mini, nan, nan, '-', 'Color', col{k});  A{k}.mp = plot(mini, nan, nan, 'o', 'MarkerFaceColor', papel, 'MarkerEdgeColor', 'none', 'MarkerSize', 4);
    end
    ae = axes(fig, 'Position', [.06 .07 .92 .17], 'Color', panel, 'XColor', suave, 'YColor', suave);  hold(ae, 'on');  grid(ae, 'on');
    T = max(H(1).F(end).t, H(2).F(end).t);
    ymax = max(2, 1.1*max(abs([[H(1).F.e], [H(2).F.e]])));
    if ~isempty(apagon), patch(ae, apagon([1 2 2 1]), [-ymax -ymax ymax ymax], col{2}, 'FaceAlpha', .15, 'EdgeColor', 'none'); end
    plot(ae, [0 T], [.8 .8], ':', 'Color', [.95 .75 .3]);  plot(ae, [0 T], [-.8 -.8], ':', 'Color', [.95 .75 .3]);
    plot(ae, [0 T], [1.5 1.5], '--', 'Color', rojo);  plot(ae, [0 T], [-1.5 -1.5], '--', 'Color', rojo);
    text(ae, T*.005, 1.5, ' borde del carril (1,5 m)', 'Color', rojo, 'FontSize', 8, 'VerticalAlignment', 'bottom');
    text(ae, T*.005, .8, ' roce con un cono (0,8 m)', 'Color', [.95 .75 .3], 'FontSize', 8, 'VerticalAlignment', 'bottom');
    xlim(ae, [0 T]);  ylim(ae, [-ymax ymax]);  xlabel(ae, 'tiempo [s]');  ylabel(ae, 'error lateral [m]');
    le = {plot(ae, nan, nan, '-', 'Color', col{1}, 'LineWidth', 1.6), plot(ae, nan, nan, '-', 'Color', col{2}, 'LineWidth', 1.6)};

    v = VideoWriter(archivo, 'MPEG-4');  v.FrameRate = 40;  v.Quality = 95;  open(v);
    n = max(numel(H(1).F), numel(H(2).F));  tam = [];
    for f = 1:(n + 100)
        j0 = min(f, n);
        set(reloj, 'String', sprintf('t = %5.1f s', (j0-1)*0.05));
        if ~isempty(apagon), set(ban, 'Visible', onoff((j0-1)*0.05 >= apagon(1) && (j0-1)*0.05 <= apagon(2))); end
        for k = 1:2
            F = H(k).F;  j = min(f, numel(F));  x = F(j).X;  y = F(j).Y;  ps = F(j).psi;
            set(A{k}.rastro, 'XData', [F(1:j).X], 'YData', [F(1:j).Y]);
            e = [F(1:j).e];  XX = [F(1:j).X];  YY = [F(1:j).Y];  m = abs(e) > 1.5;
            set(A{k}.fuera, 'XData', XX(m), 'YData', YY(m));
            c = cos(ps);  sn = sin(ps);  q = [1.4 .7; 1.4 -.7; -1.4 -.7; -1.4 .7];
            set(A{k}.coche, 'XData', x + c*q(:,1) - sn*q(:,2), 'YData', y + sn*q(:,1) + c*q(:,2));
            set(A{k}.fant, 'XData', F(j).Xh, 'YData', F(j).Yh);
            if k == 2 && H(k).local
                a = ps + linspace(-pi/3, pi/3, 25);
                set(A{k}.fan, 'XData', [x, x + 12*cos(a)], 'YData', [y, y + 12*sin(a)]);
                Lg = F(j).linea;
                if size(Lg,1) >= 2      % lo que usa el controlador, dibujado respecto al coche real
                    po = F(j).pose;  co = cos(po(3));  so = sin(po(3));
                    xl = co*(Lg(:,1)-po(1)) + so*(Lg(:,2)-po(2));  yl = -so*(Lg(:,1)-po(1)) + co*(Lg(:,2)-po(2));
                    set(A{k}.linea, 'XData', x + c*xl - sn*yl, 'YData', y + sn*xl + c*yl);
                end
            end
            xlim(A{k}.ax, x + [-17 17]);  ylim(A{k}.ax, y + [-10.5 10.5]);
            if j == numel(F) && H(k).fin
                if H(k).emax < 1.5, txt = sprintf('META · %.1f s', F(end).t); cc = verde;
                else, txt = sprintf('META con salidas de carril · %.1f s', F(end).t); cc = rojo; end
            elseif abs(F(j).e) > 1.5
                txt = sprintf('¡FUERA DEL CARRIL! %.1f m', abs(F(j).e));  cc = rojo;
            else
                txt = sprintf('%4.1f m/s · error %.2f m', F(j).vx, abs(F(j).e));  cc = papel;
            end
            set(A{k}.estado, 'String', txt, 'Color', cc);
            set(A{k}.mr, 'XData', XX, 'YData', YY);  set(A{k}.mp, 'XData', x, 'YData', y);
            set(le{k}, 'XData', [F(1:j).t], 'YData', e);
        end
        drawnow;
        fr = getframe(fig);  im = fr.cdata;
        if isempty(tam), tam = size(im); tam(1:2) = 2*floor(tam(1:2)/2); end
        im2 = zeros(tam, 'uint8');  hh = min(tam(1), size(im,1));  ww = min(tam(2), size(im,2));
        im2(1:hh, 1:ww, :) = im(1:hh, 1:ww, :);
        writeVideo(v, im2);
    end
    close(v);  close(fig);
    fprintf('   vídeo guardado: %s\n', archivo);
end

function s = onoff(b), if b, s = 'on'; else, s = 'off'; end, end
