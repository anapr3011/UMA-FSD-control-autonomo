# Proyecto Formula Student Driverless · Sistemas de Control de Vehículos

**Autora:** Ana Pérez Ruiz  
**Profundización:** Pure Pursuit frente a Stanley, siguiendo la línea central
completa o una línea central local reconstruida con un sensor de conos
(triangulación de Delaunay).

Asignatura Sistemas de Control de Vehículos · Grado en Ingeniería Electrónica,
Robótica y Mecatrónica · Universidad de Málaga · curso 2026/27.
Código en MATLAB (probado en R2026b).

## Contenido del repositorio

| Carpeta / archivo | Qué hay |
|---|---|
| `modulos/` | **El código del proyecto**: las funciones que se llaman desde el `main` (sección 2). |
| `main.m` | Mi script central: simula una vuelta, compara Pure Pursuit y Stanley y prueba los módulos con `simularE4` de la P5. |
| `utilidades/` | Pista, bucles de simulación y error lateral, para `main.m` y las pruebas. |
| `pruebas/` | `comparar_profesor.m` (modelo base frente a mis módulos, y los vídeos), `comprobar_casos.m` (batería de 54 casos) y `probar_mapeo.m` (varias vueltas sin dar la pista, sección 3.2), con sus resultados. |
| `videos/` | Los cuatro vídeos antes/después hechos en MATLAB y su tabla de resultados. |

Parte de un modelo base, todo lo que he añadido está marcado con la palabra `NUEVO`.

### Vídeos (modelo base de la P5 frente a mis módulos)

- [V1 · Autocross en la pista de la P4](videos/V1_autocross.mp4): 26,5 s → 13,3 s.
- [V2 · Autocross con apagón de GPS y sesgo del giróscopo](videos/V2_fallo_GPS.mp4): el modelo base se sale; el mío completa la vuelta.
- [V3 · Aceleración, 75 m](videos/V3_aceleracion.mp4): 9,8 s → 4,1 s.
- [V4 · Skidpad, dos vueltas al círculo](videos/V4_skidpad.mp4): 14,0 s → 10,4 s.

Para repetirlo todo: abrir MATLAB en la carpeta del repositorio, `cd pruebas` y
ejecutar `comparar_profesor` (resultados y vídeos) o `comprobar_casos` (batería).

---

Este README explica cómo usar mis funciones desde el `main` del profesor:
qué funciones entrego, sus firmas, **todos los parámetros y campos nuevos** que
leen o crean, sus valores por defecto y qué pasa si el `main` no los define.

---

## 1. Resumen para el profesor

- Entrego **una función por módulo**, con **el mismo nombre y los mismos
  argumentos que en P5**. No cambia ninguna firma. Hay **un archivo nuevo**,
  `pistaCompartida.m` (sección 2.1), que solo usan mis propios módulos.
- **Hay que copiar la carpeta `modulos` ENTERA**, con `pistaCompartida.m`. Si
  falta ese archivo, MATLAB da el error `Undefined function 'pistaCompartida'`
  y el coche no arranca.
- Todo lo nuevo está marcado en el código con la palabra `NUEVO`.
- Todos los parámetros nuevos son **campos de `p`** (`p.ley`, `p.local`,
  `p.k_st`, `p.k_soft`, `p.k_ff`, `p.k_base`, `p.sens.*`, `p.vp.*`).
  **Ninguno es obligatorio.**
- **Con el `p` de la Práctica 5, sin ningún campo nuevo, se activa la configuración de
  competición** (los valores por defecto de la sección 4):
  1. perfil de velocidad limitado por adherencia (a_lat = 12 m/s²) con
     anticipación, calculado sobre la pista que el `main` pasa a `controlLateral`;
  2. Pure Pursuit;
  3. línea local de los conos (Delaunay) si la pista es un circuito cerrado sin
     cruces; en una recta (aceleración) o en un 8 (skidpad), la pista completa.
- **Para volver exactamente al comportamiento de la Práctica 5**, basta con añadir:

```matlab
p.vp.modo = 'no';   % velocidad constante ref.v_set
p.local   = false;  % línea central completa
```

### 1.1 Qué cambia en cada prueba con el `p` de P5 (MATLAB, EKF de P5)

| Prueba | Modelo base (P5) | Mis módulos, valores por defecto |
|---|---|---|
| Autocross, pista de P4 (3 vueltas) | 26,5 s · error máx. 0,63 m | **13,3 s** · error máx. 0,77 m · 0 roces |
| Autocross con apagón de GPS (6–11 s) y giróscopo con sesgo | 27,0 s · se sale en 2 de 3 vueltas (2,65 m) | **13,2 s** · 3 de 3 vueltas · error máx. 0,76 m |
| Aceleración (recta, 75 m) | 9,8 s | **4,1 s** |
| Skidpad (dos vueltas a un círculo de 9,1 m) | 14,0 s | **10,4 s** |
| Emergencia (`simularE4` de P5) | para a 15,1 m del obstáculo | para a 25,2 m (llega a 18 m/s; el TTC frena antes) |
| ADAS, coche delante a 6 m/s | distancia mínima 13,9 m | 13,6 m (respeta `ref.v_set`) |

Comprobado en MATLAB R2026b con `pruebas/comparar_profesor.m` (no forma
parte de la entrega): usa el `p` de la P5 sin ningún parámetro nuevo, como el
`main` del profesor. "Roce" = error lateral mayor de 0,8 m (el coche mide 1,4 m
y los conos están a 1,5 m del centro).

### 1.2 Protecciones: no sé qué `path` ni qué `v_set` usa en cada prueba

El profesor no nos dice qué pista (`path`) ni qué velocidad (`ref.v_set`) usa
su `main` en cada prueba. Por eso los módulos se protegen ante una pista
abierta, una pista en 8, un coche delante y un cambio de pista:

- **Pista abierta** (el último punto lejos del primero, como una recta de
  aceleración): ni el perfil ni Pure Pursuit dan la vuelta al llegar al final
  (antes Pure Pursuit buscaba el objetivo al principio de la pista, detrás del
  coche), y el perfil obliga a **pararse al final** de la pista, como la caja de
  frenada de la P1.
- **Pista en 8** (skidpad) o abierta: no se usa la línea de los conos, porque en
  el cruce Delaunay uniría conos de los dos círculos. Se sigue `path` como en P4.
- **Coche delante** (`ref.lead_X` a menos de 100 km): no se usa el perfil; el
  control es **el ACC puro de la P3** con `ref.v_set`.
- **Orden de parar** (`ref.v_set` < 0,5 m/s, como hace la P1 al pasar la meta,
  o el final de una pista abierta): **frenada máxima** (`-p.Fx_brake_max`) sin
  el límite de jerk. Con el perfil el coche cruza la meta a ~24 m/s (con la P5,
  a 8); con el jerk limitado tardaría 0,7 s en empezar a frenar fuerte y se
  pasaría de una caja de frenada de 25 m (se paraba en x ≈ 105 m).
- **`est` sin posición** (el simulador de la P3 solo rellena `est.X` y `est.vx`):
  no se usa el perfil (necesita `X` e `Y`); se va a `ref.v_set`, como en P3.
  Antes daba el error `Reference to non-existent field 'Y'`.
- **Apagón de GPS largo**: el perfil sabe por dónde va el coche contando los
  metros recorridos (odometría, `vx·dt`), no con la posición del EKF, que sin
  GPS se desvía y haría frenar para la curva equivocada. Solo se corrige hacia
  el EKF cuando el GPS lleva más de 2 s funcionando. Si lleva más de 1 s sin GPS,
  el coche va al 85 % de la velocidad del perfil (`p.vp.f_sin_gps`).
- **Primer paso** (aún no hay pista guardada): velocidad `ref.v_set` y sin conos.
- **Sensor de conos sin `p.sens.ci`**: `sensores` coloca los conos a partir de la
  pista guardada en `pistaCompartida` y los mide desde la posición REAL del coche.
  Así, con el `main` del profesor, la línea de los conos y la odometría siguen
  funcionando aunque falle el GPS.
- **No llega la pista completa** (`path` vacío o con menos de 3 puntos): **modo
  mapeo** (sección 3.2). El coche gira con la línea de los conos, la vuelta 1 va
  a la velocidad que permite lo que ve el sensor y desde la vuelta 2 usa un perfil
  de velocidad hecho con lo recorrido en la vuelta 1. Con la pista completa (el
  `main` del profesor) este modo no se activa y nada cambia.
- **La pista cambia** entre pruebas (aunque no se borre la memoria de MATLAB):
  el perfil se recalcula solo y `controlLateral` vuelve a mirar si la nueva
  pista es un circuito o un tramo abierto en cada llamada.

## 2. Funciones que entrego (carpeta `modulos`)

Las firmas son las de la Práctica 5. El `main` las llama en este orden en cada paso:

| Orden | Función (archivo) | Firma | Práctica | ¿La he cambiado? |
|---|---|---|---|---|
| 1 | `sensores.m` | `med = sensores(z, u, p, k)` | P5 | Añade un sensor de conos medido desde la posición real (sección 5). GPS e IMU sin cambios. |
| 2 | `estimadorEstado.m` | `[est, mem] = estimadorEstado(med, u, p, mem, dt)` | P5 | EKF sin cambios. Al final pasa las medidas de conos a `est` si existen. |
| 3 | `controlLongitudinal.m` | `[Fx, mem] = controlLongitudinal(est, ref, p, mem)` | P1–P3 | ACC sin cambios. La velocidad objetivo sale de un **perfil de velocidad** (activo por defecto; sección 4.3). |
| 4 | `controlLateral.m` | `[delta, mem] = controlLateral(est, path, p, mem)` | P4 | **Aquí está mi profundización** (sección 3). |
| 5 | `frenadoEmergencia.m` | `[stop, mem] = frenadoEmergencia(est, obst, p, mem)` | P5 | Sin cambios. |
| 6 | `pasoDinamico.m` | `z_next = pasoDinamico(z, u, p, dt)` | P1+P2 | Sin cambios. |

Cada archivo lleva dentro sus funciones auxiliares (funciones locales). Hay que
**copiar la carpeta `modulos` entera**, porque incluye `pistaCompartida.m`.

### 2.1 Archivo NUEVO: `pistaCompartida.m`

| | |
|---|---|
| **Firma** | `pistaCompartida(path, local)` (guardar) · `[P, local] = pistaCompartida()` (leer) · en modo mapeo también `pistaCompartida(path, local, vista)` y `[P, local, vista] = pistaCompartida()` |
| **Quién lo llama** | `controlLateral` guarda en cada paso la pista y si usa la línea de los conos (`local`); `controlLongitudinal` lee la pista (perfil de velocidad) y `sensores` lee las dos cosas (para colocar y medir los conos). El `main` **no** tiene que llamarla. |
| **Por qué existe** | El perfil de velocidad está en `controlLongitudinal`, pero ese módulo no recibe la pista: solo `controlLateral` la recibe (argumento `path`). Como el `main` del profesor no define `p.path`, hace falta otra forma de pasarla sin cambiar las firmas. |
| **Cómo funciona** | Una variable `persistent` de MATLAB: conserva su valor entre llamadas a la función. |
| **Si el `main` define `p.path`** | Se usa `p.path` y `pistaCompartida` se ignora. |
| **Cuidado** | `clear all` o `clear pistaCompartida` la vacían; entonces el primer paso usa `ref.v_set` y en el siguiente ya hay pista. |
Solo usa MATLAB base (sin toolboxes). Probado en MATLAB R2026b.

---

## 3. Qué hace mi `controlLateral`

1. **Elige la ley de giro** según `p.ley`:
   - `'pp'`: el Pure Pursuit de P4/P5 (el código del profesor, sin cambios en la
     ley).
   - `'stanley'`: ley de Stanley, `delta = e_psi − atan(k_st·e / (k_soft + vx))`,
     con el error lateral `e` y de rumbo `e_psi` medidos en el eje delantero.
2. **Elige la referencia** según `p.local`:
   - `false`: la línea central completa `path` que le pasa el `main` (como P4).
   - `true`: una **línea local** reconstruida con un sensor de conos y la
     triangulación de Delaunay (explicado paso a paso en la sección 3.1).
3. **Odometría** (`p.sens.odo = true`, por defecto): la línea local se guarda y
   se sigue con una posición calculada solo con `est.vx` y `est.r` (IMU), sin las
   correcciones del GPS. Así un salto o un apagón del GPS no mueve la línea.
   **Solo se usa si los conos se midieron desde la posición real**
   (`p.sens.desde = 'real'`, por defecto); en el modo de la ficha (`'estimado'`)
   los conos ya vienen medidos desde la pose del EKF y mezclar dos poses empeora
   el seguimiento.
4. **Modo automático** (`p.local = 'auto'`, por defecto): decide una vez, mirando
   `path`, si usar la línea de los conos (circuito cerrado sin cruces) o la pista
   completa (recta o 8). Ver `esCircuitoSimple` dentro de `controlLateral.m`.
5. **Stanley con prealimentación de curvatura** (`p.k_ff = 1`, por defecto; solo
   con `p.ley = 'stanley'`): suma `atan(L·κ) + Kus·vx²·κ`, el giro que pide la
   curva, con κ medida sobre `p.k_base` metros y el gradiente de subviraje `Kus`
   del modelo de P2. Permite curvas más rápidas.
6. **Guarda la pista** en `pistaCompartida` para el perfil de velocidad.
7. **Sin pista completa** (`path` vacío): sigue siempre la línea de los conos y
   guarda en `pistaCompartida` lo que ve, en ejes del coche (sección 3.2).

### 3.1 Cómo hice el sensor de conos

En una prueba real de Formula Student Driverless el coche no conoce la pista:
solo ve conos azules (izquierda) y amarillos (derecha) con un LiDAR o una
cámara. Los equipos reales (AMZ, por ejemplo) unen los conos con una
triangulación de Delaunay y siguen los puntos medios. Mi sensor simula eso.

**1. Dónde están los conos.** A 1,5 m a cada lado de la línea central (la mitad
de `p.sens.ancho = 3 m`), uno cada ~3,5 m (`p.sens.sep`), con la misma fórmula
que `generarPista` de la P4/P5. Salen de `p.sens.ci`/`p.sens.cd` si el `main`
los define; si no, de la pista (`pistaCompartida` en `sensores`, `path` en
`controlLateral`).

**2. Qué mide el sensor** (función `medirConos`, 20 veces por segundo,
`p.sens.dt = 0,05 s`):

| Paso | Qué hace | Parámetro |
|---|---|---|
| a | Pasa cada cono a ejes del coche (x hacia delante, y a la izquierda) girando con el rumbo | — |
| b | Calcula la distancia y el ángulo a cada cono, como un LiDAR | — |
| c | Se queda con los que están a menos de 12 m y dentro de ±60° | `p.sens.rango`, `p.sens.fov` |
| d | Pierde algunos al azar: cada cono visible se detecta con probabilidad 0,9 | `p.sens.pdet` |
| e | Añade ruido gaussiano: 0,10 m en distancia y 1° en ángulo | `p.sens.sig_d`, `p.sens.sig_ang` |

**3. Desde dónde se mide.** Por defecto (`p.sens.desde = 'real'`) lo hace
`sensores.m` desde la posición **real** del coche (`z`), igual que el giróscopo
mide el giro real. Las medidas viajan `med` → `estimadorEstado` → `est` →
`controlLateral`. En el modo de la ficha (`'estimado'`) se simula dentro de
`controlLateral` desde la posición que da el EKF; es menos realista, porque si
el GPS falla los conos "se mueven" con el error del EKF.

**4. De los conos a la línea central** (función `lineaCentralLocal`):

1. Triangulación de Delaunay de todos los conos detectados (`delaunayTriangulation`).
2. Se quedan los lados que unen un cono azul con uno amarillo y miden menos de
   2 × 3 m: son los que cruzan la pista.
3. El punto medio de cada uno de esos lados está en el centro de la pista.
4. Se ordenan empezando por el más cercano al coche y saltando al vecino más
   próximo (se corta si el salto pasa de 5 m).
5. Se suavizan con una media de 3 puntos.
6. Se reparten cada 0,5 m.

**5. Colocación y memoria** (función `lineaDelSensor`): la línea se pasa a
coordenadas del mapa con la pose del coche y se le pegan detrás los últimos 6 m
ya vistos (`unirCola`), porque Stanley mide el error en el eje delantero, donde
el sensor ya no ve. Con `p.sens.odo = true` esa pose es la de **odometría**
(velocidad + giróscopo, sin GPS): como la línea se coloca y se sigue con la
misma pose, un error de posición mueve la línea junto con el coche y no afecta
al seguimiento.

---

### 3.2 Modo mapeo: varias vueltas sin que nadie dé la pista

En el Trackdrive real de Formula Student Driverless el coche no conoce el
circuito: en la primera vuelta lo recorre con lo que ven sus sensores y lo
mapea, y en las siguientes usa ese mapa para ir más rápido. Las prácticas no
hacen esto: el `main` siempre pasa la línea central completa (`path`).

Mis módulos lo hacen **solo si el `main` no da la pista completa** (`path`
vacío o con menos de 3 puntos, y los conos en `p.sens.ci` y `p.sens.cd`). Con
la pista completa, como en el `main` del profesor, no se activa.

**Para girar no hace falta mapa.** `controlLateral` sigue en todas las vueltas
la línea que reconstruyen los conos (sección 3.1), igual que ahora.

**Para la velocidad, sí.** Sin mapa el coche solo sabe lo que ve, unos 10 m por
delante. Para frenar de 24 m/s a los 7 m/s de la curva cerrada hacen falta unos
33 m, así que no puede ir rápido sin saber lo que viene. `controlLongitudinal`:

1. **Vuelta 1 (exploración).** La velocidad objetivo es la más alta desde la que
   se puede frenar a tiempo para todos los puntos que se ven (cada uno con su
   velocidad de curva, `v² = a_lat/κ`) y llegar a `v_explora` = 8 m/s al final
   de lo visto, porque detrás puede haber cualquier curva. Se descuenta lo que
   el coche recorre antes de empezar a frenar (`vx·t_prev`), por el jerk del ACC.
2. **Mientras, se hace el mapa.** En cada paso se apunta la curvatura que hace
   el coche, `κ = r/vx` (giróscopo entre velocidad), en tramos de 0,5 m de
   metros recorridos. No hace falta el GPS para esto.
3. **Fin de la vuelta.** Cuando el coche pasa a menos de 4 m de la salida (según
   el EKF) tras haber recorrido más de 30 m. Con ese mapa (curvatura suavizada
   en 3 m) se calcula el perfil de velocidad con las mismas pasadas que con la
   pista completa (`perfilCurvatura`).
4. **Vueltas 2 y siguientes.** La velocidad sale del perfil del mapa según los
   metros recorridos desde la salida, con la anticipación de siempre y 2 m de
   margen por si la vuelta no cuadra al metro. Si el EKF no detecta la salida,
   la vuelta se cierra igualmente al pasar 10 m de la longitud de la vuelta 1.

Probé también lo contrario: girar siguiendo el mapa de la vuelta 1 en vez de
los conos. Sale peor (sección 8.6), porque el mapa se construye con la posición
del EKF y queda desplazado hasta 1 m. Por eso el mapa solo se usa para la
velocidad.

Resultados en la sección 8.5. Para probarlo: `cd pruebas` y `probar_mapeo`.

## 4. Parámetros NUEVOS (todos son campos de `p`, ninguno obligatorio)

Si el `main` no define un campo, la función usa el valor de la columna
"Por defecto". Con todos los valores por defecto, el resultado es el de P5.

### 4.1 Control lateral (los lee `controlLateral`)

| Parámetro | Tipo | Unidades | Por defecto | Qué hace |
|---|---|---|---|---|
| `p.ley` | texto | — | `'pp'` | Ley de giro: `'pp'` (Pure Pursuit) o `'stanley'`. |
| `p.local` | lógico o texto | — | `'auto'` | `false`: sigue `path` completo. `true`: sigue la línea del sensor de conos. `'auto'`: conos solo si `path` es un circuito cerrado sin cruces. |
| `p.k_st` | número | 1/s | `2.5` | Stanley: ganancia del error lateral. Solo se usa con `p.ley = 'stanley'`. |
| `p.k_soft` | número | m/s | `1.0` | Stanley: se suma a la velocidad para no dividir por casi cero al arrancar. |
| `p.k_ff` | número | — | `1` | Stanley: `1` añade prealimentación de curvatura, `atan(L·κ) + Kus·vx²·κ`, para curvas rápidas. `0`: Stanley clásico. |
| `p.k_base` | número | m | `2.5` | Stanley con `k_ff`: distancia sobre la que se mide la curvatura κ de la línea (más corta = más ruido). |

### 4.2 Sensor de conos y línea local (estructura `p.sens`; solo se usan con `p.local = true`)

| Parámetro | Tipo | Unidades | Por defecto | Qué hace |
|---|---|---|---|---|
| `p.sens.rango` | número | m | `12` | Alcance del sensor. |
| `p.sens.fov` | número | rad | `120*pi/180` | Campo de visión total (±60°). |
| `p.sens.pdet` | número | 0–1 | `0.9` | Probabilidad de detectar un cono visible. |
| `p.sens.sig_d` | número | m | `0.10` | Desviación típica del ruido en la distancia medida. |
| `p.sens.sig_ang` | número | rad | `pi/180` | Desviación típica del ruido en el ángulo medido (1°). |
| `p.sens.dt` | número | s | `0.05` | Periodo del sensor (20 Hz). |
| `p.sens.sep` | número | m | `3.5` | Separación entre conos consecutivos. |
| `p.sens.ancho` | número | m | `3.0` | Ancho de la pista (distancia entre conos izquierdo y derecho). |
| `p.sens.lmax` | número | — | `2.0` | Descarta aristas de la triangulación más largas que `lmax·ancho`. |
| `p.sens.salto` | número | m | `5.0` | Distancia máxima entre dos puntos seguidos de la línea local. |
| `p.sens.suav` | número | — | `3` | `3`: media móvil de 3 puntos. `1`: sin suavizar. |
| `p.sens.ds` | número | m | `0.5` | Distancia entre puntos de la línea local tras remuestrear. |
| `p.sens.cola` | número | m | `6.0` | Metros de línea ya vista que se recuerdan por detrás del coche. |
| `p.sens.desde` | texto | — | `'real'` | `'real'`: lo simula `sensores` desde la posición real (con `p.sens.ci`/`cd` o, si no existen, con la pista de `pistaCompartida`). `'estimado'`: el sensor se simula dentro de `controlLateral` desde `est` (como dice la ficha). |
| `p.sens.odo` | lógico | — | `true` | `true`: guarda y sigue la línea local con odometría (sin GPS). Solo actúa con `p.sens.desde = 'real'`. |

### 4.3 Perfil de velocidad (estructura `p.vp`; lo lee `controlLongitudinal`)

Activo por defecto. Se apaga con `p.vp.modo = 'no'`.

| Parámetro | Tipo | Unidades | Por defecto | Qué hace |
|---|---|---|---|---|
| `p.vp.modo` | texto | — | `'completo'` | `'no'`: velocidad constante `ref.v_set` (como P5). `'completo'`: perfil de velocidad. |
| `p.vp.v_top` | número | m/s | `25` | Velocidad máxima del perfil. |
| `p.vp.a_lat` | número | m/s² | `12` | Aceleración lateral admitida en curva. |
| `p.vp.a_fren` | número | m/s² | `8` | Deceleración con la que se cuenta para frenar antes de una curva. |
| `p.vp.a_acel` | número | m/s² | `6` | Aceleración con la que se cuenta al salir de una curva. |
| `p.vp.t_prev` | número | s | `0.6` | Anticipación: la velocidad objetivo es la mínima del perfil en los próximos `vx·t_prev` metros. Hace falta porque el ACC limita el jerk y tarda ~0,8 s en pasar de acelerar a frenar. |
| `p.vp.f_sin_gps` | número | — | `0.85` | Si lleva más de 1 s sin GPS, la velocidad objetivo se multiplica por este factor. |
| `p.vp.v_explora` | número | m/s | `8` | Modo mapeo, vuelta 1: velocidad a la que tiene que poder llegar al final de lo que ve. |
| `p.vp.ds_mapa` | número | m | `0.5` | Modo mapeo: largo de cada tramo del mapa de curvatura. |
| `p.vp.suav_mapa` | número | m | `3` | Modo mapeo: longitud de la media móvil que suaviza la curvatura del mapa. |
| `p.vp.margen_mapa` | número | m | `2` | Modo mapeo, vueltas 2+: metros que se miran de más, además de la anticipación. |

La pista del perfil es `p.path` si existe; si no, la que `controlLateral` guardó
en `pistaCompartida` (sección 2.1). Si la pista se cierra, el perfil es de
circuito; si no, de tramo abierto (y la velocidad al final es 0). El perfil NO se
usa si hay coche delante, si `ref.v_set` < 0,5 m/s o si `est` no tiene `X` e `Y`:
entonces la velocidad objetivo es `ref.v_set`, como en P3/P5.

### 4.4 Datos que el `main` tiene que crear SOLO para las opciones avanzadas

| Campo | Tipo | Lo lee | Cuándo hace falta | Qué es | Cómo se crea en el `main` |
|---|---|---|---|---|---|
| `p.sens.ci` | matriz N×2 | `sensores` | `p.local = true` y `p.sens.desde = 'real'` | Posiciones [X Y] de los conos izquierdos | `p.sens.ci = cono_izq(1:paso:end,:);` |
| `p.sens.cd` | matriz N×2 | `sensores` | igual | Posiciones [X Y] de los conos derechos | `p.sens.cd = cono_der(1:paso:end,:);` |
| `p.path` | matriz N×2 | `controlLongitudinal` | Opcional: si no existe, se usa la pista guardada en `pistaCompartida` | Línea central de la pista | `p.path = centro;` |

Para el **modo mapeo** (sección 3.2) el `main` pone los conos en `p.sens.ci` y
`p.sens.cd` y llama a `controlLateral(est, zeros(0,2), p, mem)`: sin pista.

`paso` es cada cuántos puntos de la pista se pone un cono (en la pista de
P4/P5, `paso = 4` da unos 3,4 m entre conos).

**Si `p.sens.desde = 'real'` pero el `main` no define `p.sens.ci` y
`p.sens.cd`** (el caso del `main` del profesor), `sensores` coloca los conos a
partir de la pista guardada en `pistaCompartida`. No da error.

### 4.5 Parámetros de P5 que usan mis funciones (ya existen en el `p` de P5)

`p.ld`, `p.lt`, `p.Ld0`, `p.kLd`, `p.delta_max`, `p.dt` (los usa
`controlLateral`; `p.dt` también para la odometría y el periodo del sensor).
`p.m`, `p.Cad`, `p.Cat` (Stanley con prealimentación, para el subviraje).
No he cambiado su significado.

---

## 5. Campos NUEVOS en estructuras que ya existían

No se crea ninguna estructura nueva: solo se añaden campos. `u` no cambia (sigue
siendo el vector `[Fx; delta]`).

### `med` (salida de `sensores`)

Solo existen si se usa la línea de los conos (`p.local = true`, o `'auto'` en un
circuito sin cruces) y `p.sens.desde = 'real'` (por defecto).

| Campo | Tipo | Qué es |
|---|---|---|
| `med.hay_conos` | lógico | `true` en los pasos en que el sensor de conos mide (cada `p.sens.dt`). |
| `med.conos_izq` | matriz M×2 | Conos izquierdos medidos, en ejes del coche [x delante, y izquierda] (m). |
| `med.conos_der` | matriz M×2 | Conos derechos medidos, en ejes del coche (m). |

### `est` (salida de `estimadorEstado`)

Copia tal cual los tres campos anteriores de `med`, igual que P5 ya copia el
giróscopo en `est.r`. Si `med` no los trae, `est` tampoco.

Además, siempre:

| Campo | Tipo | Qué es |
|---|---|---|
| `est.hay_gps` | lógico | Copia de `med.hay_gps` (de P5): si en este paso ha llegado GPS. Lo usa el perfil de velocidad para saber cuánto tiempo lleva sin GPS. Si `est` no lo trae (P3), se supone que sí hay GPS. |

### `mem` de `controlLateral`

El `main` solo tiene que inicializar `mem.idx = 1`, como en P5 (si no lo
hace, la función lo crea). El resto lo crea y usa la propia función:

| Campo | Qué guarda |
|---|---|
| `mem.idx` | Índice del punto objetivo de Pure Pursuit (de P5). |
| `mem.delta_prev` | Último giro, por si en un paso no hay línea local. |
| `mem.local_auto` | Resultado de `p.local = 'auto'` para esta pista (`true` = línea de los conos). |
| `mem.pose` | Posición [X Y psi] con la que se guarda y se sigue la línea local. |
| `mem.odo` | Posición de odometría (solo con `p.sens.odo = true`). |
| `mem.linea` | Línea local actual, en coordenadas globales. |
| `mem.n`, `mem.nsens` | Contador de pasos y pasos entre lecturas del sensor. |
| `mem.cono_izq`, `mem.cono_der` | Conos que usa el modo `'estimado'`. |

### `mem` de `controlLongitudinal`

| Campo | Qué guarda |
|---|---|
| `mem.Fx_prev` | Fuerza del paso anterior (de P5; si el `main` no la inicializa, se pone a 0). |
| `mem.vpath` | Pista con la que se calculó el perfil (si cambia, se recalcula). |
| `mem.vperfil` | Perfil de velocidad de esa pista. |
| `mem.vcerrada` | `true` si la pista es un circuito; `false` si es un tramo abierto. |
| `mem.sacum` | Distancia a lo largo de la pista hasta cada punto, para la anticipación. |
| `mem.s` | Por dónde va el coche a lo largo de la pista (m), por odometría. |
| `mem.t_sin` | Tiempo seguido sin GPS (s). |
| `mem.t_fiable` | Tiempo seguido con GPS (s); con más de 2 s se corrige `mem.s` hacia el EKF. |
| `mem.mapa` | Solo en modo mapeo: salida (`x0`, `y0`), metros de la vuelta (`s`), número de vuelta (`vuelta`), suma y número de curvaturas por tramo (`ksum`, `n`), perfil del mapa (`perfil`) y longitud de la vuelta 1 (`L`). |

---

## 6. Configuraciones recomendadas

| Para qué | Qué poner en el `main` |
|---|---|
| Igual que P5 | Nada. |
| Comparar Pure Pursuit y Stanley (línea completa) | `p.ley = 'pp'` o `'stanley'` |
| Percepción local, como dice la ficha | `p.local = true` |
| Percepción local robusta a fallos del GPS | Nada: es lo que hacen los valores por defecto. Con `p.sens.ci`, `p.sens.cd` (4.4) se usan esos conos en vez de colocarlos a partir de la pista. |

---

## 7. Cómo ejecutar mi propio script central

```
proyecto_modular/
├── main.m            mi script central de prueba
├── README.md
├── modulos/          las funciones que entrego (sección 2)
├── utilidades/       pista, bucles de simulación y error lateral
└── pruebas/          comparar_profesor.m (antes/después + vídeos), comprobar_casos.m (batería, sección 8.4) y probar_mapeo.m (sección 8.5)
```

1. Abrir MATLAB en la carpeta `proyecto_modular`.
2. Ejecutar `main`. Añade `modulos` y `utilidades` al path, simula una vuelta,
   compara las leyes y comprueba la compatibilidad con `simularE4` de P5.

Para repetir las comprobaciones: `cd pruebas` y ejecutar `comprobar_casos`
(unos 8 min; escribe `resultados_casos.txt`), `comparar_profesor` (tabla 1.1 y
los cuatro vídeos) o `probar_mapeo` (unos 6 min; escribe `resultados_mapeo.txt`).

Las carpetas `utilidades` y `pruebas` y `main.m` son solo para mis pruebas; el
profesor no las necesita.

---

## 8. Qué he simulado, qué resultados me han dado y qué casos he comprobado

Todo en MATLAB R2026b, salvo lo marcado como "réplica en Python" (una copia de
estos mismos módulos que usé para probar muchas variantes rápido). "Error" es
la distancia lateral del coche a la línea central. A 8 m/s salvo que se diga.

### 8.1 Pure Pursuit frente a Stanley (posición real, sin EKF)

**Caso base**, pista de P4:

| Ley | Referencia | Error medio | Error máximo |
|---|---|---|---|
| Pure Pursuit | línea completa | 0,10 m | 0,62 m |
| Pure Pursuit | línea de los conos | 0,14 m | 0,70 m |
| Stanley | línea completa | 0,04 m | 0,11 m |
| Stanley | línea de los conos | 0,10 m | 0,60 m |

**Velocidad** (error máximo; línea de los conos = media de 3 semillas):

| v [m/s] | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 |
|---|---|---|---|---|---|---|---|---|
| Pure Pursuit, completa | 0,55 | 0,58 | 0,60 | 0,62 | 0,63 | 0,61 | 1,19 | 2,55 |
| Pure Pursuit, conos | 0,66 | 0,68 | 0,71 | 0,71 | 0,74 | 0,70 | 1,11 | 2,50 |
| Stanley, completa | 0,19 | 0,17 | 0,15 | 0,11 | 0,33 | 1,09 | 2,20 | 3,63 |
| Stanley, conos | 0,24 | 0,21 | 0,29 | 0,43 | 1,09 | 1,46 | 2,93 | 4,44 |

Stanley es unas 5 veces más preciso a 8 m/s; Pure Pursuit aguanta más velocidad.

**Sensor** (3 semillas por valor): el alcance tiene un umbral claro (con 4–5 m
el coche se sale siempre; desde 6 m completa el 100 %); el campo de visión
necesita al menos 90°; con solo el 30 % de conos detectados o 0,5 m de ruido
sigue completando todas las vueltas.

**Memoria de la línea ya vista:** Stanley baja de 0,20 a 0,09 m de error medio
con 6 m de memoria; a Pure Pursuit no le afecta (0,14 m).

**Otros circuitos** (línea de los conos, error máximo Pure Pursuit / Stanley):
P4 0,71 / 0,25 · P4 horario 0,72 / 0,30 · trébol 0,46 / 0,58 · chicanes
0,42 / 0,29 · riñón 0,53 / 0,34 · óvalo 0,74 / 0,30. Todas las vueltas completas.

### 8.2 Con el EKF de la P5 y fallos de GPS (3 semillas)

| Condición | Ley | Línea completa (medio / máx / vueltas) | Conos + odometría |
|---|---|---|---|
| GPS normal | Pure Pursuit | 0,16 / 0,62 m / 100 % | 0,14 / 0,73 m / 100 % |
| GPS normal | Stanley | 0,16 / 0,51 m / 100 % | 0,10 / 0,50 m / 100 % |
| Apagón 6–11 s | Pure Pursuit | 0,21 / 0,87 m / 100 % | 0,14 / 0,74 m / 100 % |
| Apagón 6–11 s | Stanley | 0,20 / 0,77 m / 100 % | 0,10 / 0,40 m / 100 % |
| Apagón + sesgo del giróscopo | Pure Pursuit | 0,33 / 1,82 m / **33 %** | 0,13 / 0,72 m / **100 %** |
| Apagón + sesgo del giróscopo | Stanley | 0,34 / 1,91 m / **33 %** | 0,08 / 0,58 m / **100 %** |
| GPS con ruido de 1,5 m | Pure Pursuit | 0,38 / 1,22 m / 100 % | 0,13 / 0,69 m / 100 % |
| GPS con ruido de 1,5 m | Stanley | 0,38 / 1,34 m / 67 % | 0,10 / 0,56 m / 100 % |

### 8.3 Ir más rápido

- **Fallo encontrado:** el primer perfil de velocidad (vuelta de 13,3 s) se probó
  con un control de velocidad sencillo, sin límite de jerk. Con el ACC de la P5,
  que tarda ~0,8 s en pasar de acelerar a frenar, el coche llegaba tarde a las
  curvas y se salía hasta 3 m (réplica en Python). Solución: **anticipación**
  (`p.vp.t_prev = 0,6 s`).
- **Fallo encontrado con la batería (9.4):** con un apagón de GPS largo (3–15 s)
  el coche se salía en 2 de 3 vueltas (2,57 m), porque el perfil buscaba la
  curva con la posición del EKF, que se había desviado: frenaba para una curva
  que no era. Solución: avance por odometría y 85 % de velocidad sin GPS
  (sección 1.2).
- **Ajuste** (réplica en Python, 6 semillas con EKF): con la línea de los conos y
  odometría, a_lat = 12–13 m/s² da vueltas de ~13 s sin tocar conos; con la línea
  completa y el EKF, a_lat = 13 ya roza conos el 10 % del tiempo. Por eso el
  valor por defecto es 12.
- **Stanley con prealimentación de curvatura:** con la línea completa aguanta
  a_lat = 14 con 0,65 m de error (sin ella, 1,20 m).
- **Resultado en MATLAB, como el `main` del profesor:** tabla de la sección 1.1.

### 8.4 Batería de casos (MATLAB, `pruebas/comprobar_casos.m`)

54 casos, cada uno con 1 a 6 semillas (el ruido de los sensores cambia con la
semilla). Resultado completo en `pruebas/resultados_casos.txt`.

- **OK**: sin errores de MATLAB, completa la prueba y nunca |e| > 1,5 m.
- **ROCE**: completa, pero en algún momento |e| > 0,8 m (el borde del coche
  llega a la línea de conos). **FALLA**: error de MATLAB, no completa o se sale.
- **INFO**: casos que no son la configuración por defecto o que no se pueden
  medir bien; se apuntan para saber hasta dónde llega.

**Resultado final: 54 casos · 0 FALLAN · 11 con algún roce** (todos de 0,81 a
0,88 m, es decir, 1 a 8 cm más allá de 0,8 m, y durante menos del 4 % del tiempo).

**Como el `main` del profesor** (el `p` de la P5, sin ningún parámetro nuevo):

| Caso | Resultado |
|---|---|
| Autocross, pista de P4, GPS normal (6 semillas) | OK · 13,27 s · 0,79 m |
| Apagón de GPS 6–11 s + sesgo del giróscopo (6 semillas) | ROCE · 13,87 s · 0,81 m · 6/6 |
| Apagón de GPS largo 3–15 s, con y sin sesgo (6 semillas) | ROCE · 14,97 s · 0,82 m · 6/6 |
| GPS con ruido de 1,5 m | ROCE · 13,31 s · 0,81 m |
| Otras pistas: P4 al revés, trébol, chicanes, riñón, óvalo | OK · 0,37–0,77 m |
| 2 vueltas seguidas · primer punto repetido al final · N = 100 y N = 1000 puntos | OK |
| Salida desde parado · `v_set` = 5 · `v_set` = 12 | OK (el perfil manda; `v_set` no cambia la vuelta) |
| Aceleración 75 m (lanzado) | OK · 4,09 s |
| Aceleración 75 m desde parado · con `v_set` = 20 | ROCE · 4,46 s · 0,83 m |
| Pista abierta de solo 100 m (¿se para al final?) | ROCE · se para en x = 98,0 m |
| `v_set` = 0 al pasar 75 m, como la P1 (caja de frenada hasta 100 m) | ROCE · se para en x = 95,0 m |
| ACC como la P3: `est` solo con `X` y `vx`, coche delante a 0, 5 y 10 m/s | OK · distancia mínima 6,0 / 13,5 / 21,0 m |
| Cambio de pista sin borrar la memoria (P4 y luego trébol) | OK |
| Skidpad, círculo a izquierdas y a derechas, 2 vueltas | OK · 10,4 s · 0,55 m |
| Skidpad en 8 (12 s) | INFO: P5 1,67 m; mis módulos 3,41 m (ver nota) |
| Emergencia (`simularE4`), obstáculo al 20, 35, 50 y 75 % de la pista | OK · para a 20,6–27,2 m |
| ADAS, coche delante a 4, 6 y 10 m/s, empezando a 15 y 40 m | OK · distancia mínima 11,0–40 m |

**Como mi `main.m`** (configuración de la profundización):

| Caso | Resultado |
|---|---|
| Pure Pursuit, línea de los conos (la de por defecto) | OK · 13,28 s · 0,78 m |
| ídem con apagón de GPS + sesgo | ROCE · 0,82 m · 3/3 |
| Pure Pursuit, línea completa | ROCE · 0,88 m · 3/3 |
| Pure Pursuit, conos en el modo de la ficha (`'estimado'`) | ROCE · 1,26 m · 3/3 |
| Pure Pursuit y Stanley, línea completa y conos, a 8 m/s sin perfil | OK · 0,57–0,75 m |
| Stanley con el perfil, sin prealimentación (conos / completa) | INFO · se sale en 1 de 3 vueltas (1,86 / 1,55 m) |
| Stanley con el perfil y prealimentación (conos / completa) | INFO · 3/3 · 1,10 / 0,98 m |
| Emergencia, como el apartado 6 de `main.m` | OK · 25,2 m |

`main.m` también se ejecuta entero sin errores (vuelta de 13,3 s, 0,78 m; la
comparación de leyes y la prueba con `simularE4` dan OK).

**Fallos que encontró la batería y que ya están corregidos** (antes: 45 casos,
4 FALLAN):

1. **Apagón de GPS largo (3–15 s):** se salía en 2 de 3 vueltas (2,57 m). Ahora
   6/6, 0,82 m (avance por odometría y 85 % de velocidad sin GPS; sección 1.2).
2. **Pista abierta:** Pure Pursuit buscaba el objetivo al principio de la pista,
   detrás del coche, y el coche no se paraba al final. Ahora se para en 98 m.
3. **Orden de parar de la P1** (`v_set` = 0 en la meta): con el perfil el coche
   cruza la meta a ~24 m/s y con el ACC se paraba en 105 m, fuera de la caja.
   Ahora frena al máximo y se para en 95 m.
4. **`est` de la P3** (solo `X` y `vx`): el perfil pedía `est.Y` y daba error.
   Ahora se usa el ACC puro y la prueba es igual que en P3.
5. **Stanley con el perfil** en `main.m`: se salía en 1 de 3 vueltas. No es la
   configuración por defecto; la comparación de leyes de `main.m` (apartado 5)
   ahora se hace a 8 m/s constantes, como dice su título.

**Nota sobre el 8:** la P2 del profesor es un círculo (`R` = 9,125 m), no un 8,
y en el círculo va bien. En un 8, el error se mide al punto más cercano de la
pista y en el cruce salta de un círculo al otro, así que no es una medida fiable;
además a 8 m/s constantes el modelo base también roza. Lo dejo como informativo.

### 8.5 Modo mapeo: tres vueltas sin dar la pista (MATLAB, `pruebas/probar_mapeo.m`)

Pista de la P4, `p` de la P5, 3 semillas, media de cada vuelta. "Pista dada" es
como el `main` del profesor; "sin pista", el modo mapeo de la sección 3.2. El
error se mide respecto a la línea central real.

| Caso | Pista | Vuelta 1 | Vuelta 2 | Vuelta 3 | Error máx. | Roce |
|---|---|---|---|---|---|---|
| GPS normal | dada | 13,39 s | 12,57 s | 12,57 s | 0,78 m | 0,0 % |
| GPS normal | sin pista | 25,04 s | 13,08 s | 12,77 s | 0,81 m | 0,0 % |
| Apagón 6–11 s (vuelta 1) + sesgo | dada | 13,99 s | 12,57 s | 12,58 s | 0,81 m | 0,1 % |
| Apagón 6–11 s (vuelta 1) + sesgo | sin pista | 24,10 s | 13,33 s | 13,07 s | 0,91 m | 0,3 % |
| Apagón 25–30 s (vuelta 2) + sesgo | dada | 13,39 s | 12,58 s | 13,12 s | 0,79 m | 0,0 % |
| Apagón 25–30 s (vuelta 2) + sesgo | sin pista | 24,31 s | 13,10 s | 12,98 s | 1,01 m | 0,3 % |

- **Vuelta 1:** sin mapa va casi al doble de tiempo (unos 25 s, como el modelo
  base a 8 m/s), porque solo puede ir tan rápido como le deja frenar lo que ve.
- **Vueltas 2 y 3:** con el mapa de la vuelta 1 se queda a 0,2–0,5 s de tener la
  pista completa, y completa todas las vueltas sin salirse, también con apagones
  de GPS. El mapa no depende del GPS: es curvatura frente a metros recorridos.
- Con apagón hay algún roce leve (error máximo 0,91–1,01 m, el 0,3 % del tiempo).

### 8.6 Ideas que probé y descarté

Las dos ideas para ir más rápido que más prometían aportan poco. Valen como
"lo probé y lo descarté, por esto":

| Idea | Resultado | Por qué la descarto |
|---|---|---|
| Trazada de carreras (exterior–interior–exterior) con optimización de la línea | Menos de un 1 % más rápido en la pista de P4 (entre 0,2 % y 2 % según la pista; ~3 % incluso dejando ±1,2 m) | La pista mide 3 m y el coche 1,4 m: solo hay ±0,65 m para desplazarse. Además necesita el mapa completo. |
| Amortiguación de guiñada en Stanley | No cambia nada | La prealimentación de curvatura ya da el giro que pide la curva. |
| Stanley con la línea de los conos a alta velocidad | Peor que Pure Pursuit, incluso con prealimentación | La curvatura de una línea local con ruido es poco fiable. Por eso la ley por defecto es Pure Pursuit. |
| Stanley con el perfil de velocidad (a_lat = 12) | Sin prealimentación se sale en 1 de 3 vueltas; con ella completa pero roza (hasta 1,10 m) | A esa velocidad Pure Pursuit es más estable (0,78 m). Stanley queda para velocidad moderada, donde es más preciso. |
| Odometría con conos medidos desde la pose del EKF (modo de la ficha) | El error máximo sube de 0,92 a 1,11 m | Mezcla dos poses distintas. La odometría solo se usa con conos medidos desde la pose real. |
| Girar siguiendo el mapa de la vuelta 1 (y la trazada optimizada sobre él), corrigiendo la pose con los conos (réplica en Python) | La vuelta baja como mucho de 13,28 a 13,09 s, pero roza el 2,7 % del tiempo (0,1 % siguiendo los conos); sin corregir, hasta 1,60 m de error | El mapa se hace con la posición del EKF y queda desplazado hasta 1,1 m (4 m si falla el GPS en la vuelta 1). Por eso en el modo mapeo se gira con los conos y el mapa solo se usa para la velocidad. |
| Sensor en el modo de la ficha con el `main` del profesor | Con apagón de GPS + sesgo se salía en 3 de 3 vueltas (hasta 9,7 m) | Los conos se movían con el error del EKF. Ahora `sensores` los coloca con `pistaCompartida` y los mide desde la pose real: 3 de 3 vueltas, 0,76 m. |

---

## 9. Referencias

1. R. C. Coulter, *Implementation of the Pure Pursuit Path Tracking Algorithm*,
   Carnegie Mellon University, CMU-RI-TR-92-01, 1992.
2. G. M. Hoffmann, C. J. Tomlin, M. Montemerlo y S. Thrun, "Autonomous
   Automobile Trajectory Tracking for Off-Road Driving: Controller Design,
   Experimental Validation and Racing", *American Control Conference*, 2007.
3. S. Thrun et al., "Stanley: The Robot that Won the DARPA Grand Challenge",
   *Journal of Field Robotics*, 23(9), 2006.
4. J. M. Snider, *Automatic Steering Methods for Autonomous Automobile Path
   Tracking*, Carnegie Mellon University, CMU-RI-TR-09-08, 2009.
5. R. Rajamani, *Vehicle Dynamics and Control*, 2.ª ed., Springer, 2012.
6. S. Thrun, W. Burgard y D. Fox, *Probabilistic Robotics*, MIT Press, 2005
   (filtro de Kalman extendido).
7. J. Kabzan et al., "AMZ Driverless: The Full Autonomous Racing System",
   *Journal of Field Robotics*, 37(7), 2020.
8. N. R. Kapania, J. Subosits y J. C. Gerdes, "A Sequential Two-Step Algorithm
   for Fast Generation of Vehicle Racing Trajectories", *Journal of Dynamic
   Systems, Measurement, and Control*, 138(9), 2016 (perfil de velocidad
   limitado por adherencia).
9. M. de Berg, O. Cheong, M. van Kreveld y M. Overmars, *Computational Geometry:
   Algorithms and Applications*, 3.ª ed., Springer, 2008 (triangulación de
   Delaunay).
