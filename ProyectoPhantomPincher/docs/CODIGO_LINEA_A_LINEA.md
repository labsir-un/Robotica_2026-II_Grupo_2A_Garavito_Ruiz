# Código línea a línea — Proyecto Estación 2

Recorrido **bloque por bloque** del código propio del proyecto (`pincher_p2`, `pincher_gazebo` y `pincher_gestos`). Cada bloque indica el archivo, las líneas (`L a–b`, contadas en los archivos de este repositorio) y explica **qué hace cada línea importante y por qué**. Los fragmentos citados son literales del código. Para el panorama general ver el [README principal](../README.md); para estudiar con preguntas y respuestas, la [guía de estudio](GUIA_ESTUDIO.md).

Convención: las rutas son relativas a `ros2_ws/src/`.

## Índice

1. [`pincher_p2/cinematica.py`](#1-pincher_p2cinematicapy)
2. [`pincher_p2/trayectoria.py`](#2-pincher_p2trayectoriapy)
3. [`pincher_p2/celda.py`](#3-pincher_p2celdapy)
4. [`pincher_p2/secuencia.py`](#4-pincher_p2secuenciapy)
5. [`pincher_p2/nodo.py`](#5-pincher_p2nodopy)
6. [`pincher_p2/orden.py`, `buzon.py`, `protocolo_tcp.py`, `puente_epson.py`, `simulador_linea.py`](#6-pincher_p2-orden-buzón-protocolo-puente-y-simulador)
7. [`pincher_gazebo/mapeo.py` y `gz_command_bridge.py`](#7-pincher_gazebo-mapeo-y-puente-de-comandos)
8. [`pincher_gazebo/escena.py`](#8-pincher_gazeboescenapy)
9. [`pincher_gazebo/escena_gz.py` y `poses.py`](#9-pincher_gazeboescena_gzpy-y-posespy)
10. [`pincher_gazebo/mundo.py` (generador del mundo)](#10-pincher_gazebomundopy)
11. [`pincher_gestos`](#11-pincher_gestos)
12. [Launch files](#12-launch-files)

---

## 1. `pincher_p2/cinematica.py`

Cinemática analítica del Pincher. **No importa ROS**, por eso se prueba con `pytest` y se reutiliza en la escena y en los scripts de planos.

*`pincher_p2/cinematica.py` · L 17–25*

**Constantes.**
- `X_HOMBRO = 0.0`: el eje 1 pasa por el origen del marco `world` (centro de la base).
- `D1 = 0.08945`: altura del eje del hombro (m). Sale de `0.08945` en `robot.xacro`.
- `LM = 0.0315`, `L2X = 0.1010`: el brazo superior no es recto; el codo está desplazado 31.5 mm. `L2 = hypot(LM, L2X) = 0.1058` es la longitud real hombro→codo.
- `A_OFF = atan2(L2X, LM)` = 72.68°: inclinación del brazo superior con q2 = 0.
- `L3 = 0.1010` antebrazo; `L4 = 0.1190` muñeca→TCP; `ALCANCE_MUNECA = L2 + L3` es el máximo alcance del centro de la muñeca.

*`pincher_p2/cinematica.py` · L 27–40*

**Límites y pinza.** `LIMITES` son ±120° (cintura) y ±100° (las otras): más estrechos que los ±150° del xacro, para seguridad. `DEDO_OFFSET` y `DEDO_GANANCIA` son la fórmula del URDF `dedo = −0.0265 − 0.008·gripper`; `PINZA_MIN` es el valor de `gripper` con los dedos más juntos y `PINZA_MAX = π/2`.

**`class SinSolucion(ValueError)` y `Pose`.** `SinSolucion` se lanza cuando no hay inversa; `Pose` es un `dataclass(frozen=True)` con `x, y, z, phi` (inmutable).

*`pincher_p2/cinematica.py` · L 55–63*

**`_plano(q)`.** Calcula codo, muñeca y TCP **en el plano vertical** de la cintura (coordenadas `r, z`):
- `th2 = A_OFF - q2`: ángulo del brazo superior respecto a la horizontal.
- `th3 = -(q2 + q3)`: ángulo del antebrazo.
- `cab = q2 + q3 + q4`: cabeceo de la herramienta (hacia abajo positivo).
- codo = `(L2·cos th2, D1 + L2·sin th2)`; muñeca = codo + `L3` en `th3`; TCP = muñeca + `L4` en `(cos cab, −sin cab)` (el signo menos porque positivo baja).

*`pincher_p2/cinematica.py` · L 66–73*

**`puntos(q)`.** Rota esos puntos por `q1` (`x = r·cos q1`, `y = r·sin q1`) y devuelve `[hombro, codo, muñeca, TCP]` en 3D. `directa(q)` devuelve solo el TCP más `phi = π/2 + q2+q3+q4`.

*`pincher_p2/cinematica.py` · L 90–114*

**`_soluciones(pose)` (cinemática inversa).**
1. `q1 = atan2(y, x − X_HOMBRO)` (0 si está sobre el eje) y `r = hypot(...)`.
2. `cab = phi − π/2`: el cabeceo pedido.
3. Centro de la muñeca: `rw = r − L4·cos(cab)`, `zw = z + L4·sin(cab)`: se «retrocede» L4 desde el TCP.
4. `dz = zw − D1`, `d = hypot(rw, dz)`: distancia hombro→muñeca. Si `d > L2+L3` o `d < |L2−L3|` no es alcanzable → `[]`.
5. Ley de cosenos: `gamma = atan2(dz, rw)` y `delta = acos((L2² + d² − L3²)/(2·L2·d))`; el codo «arriba» usa `th2 = gamma + delta` y «abajo» `gamma − delta`.
6. Con `th2` se obtiene el codo `(ec, ez)` y `th3 = atan2(zw − ez, rw − ec)`; luego `q2 = A_OFF − th2`, `q3 = −th3 − q2`, `q4 = cab − q2 − q3`.
7. Cada solución se acepta solo si está **dentro de límites** y **sin autocolisión**.

*`pincher_p2/cinematica.py` · L 122–132*

**`inversa(pose, semilla)`.** Elige la solución más cercana a la semilla (suma de cuadrados) con 10 de penalización al «codo abajo». Si no hay, lanza `SinSolucion`. `inversa_todas` devuelve las soluciones sin elegir; `pose_polar` convierte radio/azimut a x, y; `pinza_de_dedo` invierte la fórmula de los dedos.

*`pincher_p2/cinematica.py` · L 151–178*

**Autocolisión.** `_dist_segmentos` es la distancia mínima entre dos segmentos en 3D (proyección con parámetros `s, t` acotados a [0, 1]). `autocolision(pts)` compara: herramienta contra brazo superior (mínimo 30 mm) y la columna de la base (segmento vertical de z=0 a D1) contra antebrazo y herramienta (mínimo 45 mm). Devuelve una lista de textos; vacía = sin problema.

---

## 2. `pincher_p2/trayectoria.py`

*`pincher_p2/trayectoria.py` · L 11–12*

**`_quintica(s) = 10s³ − 15s⁴ + 6s⁵`.** Perfil suave de 0 a 1 con velocidad y aceleración nulas en los extremos. `V_MAX = 0.7 rad/s`, `DT = 0.1 s`, `T_MIN = 0.4 s`.

*`pincher_p2/trayectoria.py` · L 15–18*

**`duracion(q0, qf)`.** La velocidad pico de la quíntica es `1.875·Δ/T`; despejando `T = 1.875·Δ/v_max` con Δ la mayor diferencia articular. Nunca menos de `T_MIN`.

*`pincher_p2/trayectoria.py` · L 21–30*

**`articular(q0, qf)`.** Calcula `n = ceil(T/dt)` puntos y devuelve `[(t, q)]` con `q = q0 + s·(qf − q0)`. Es movimiento **en el espacio articular** (el TCP no sigue una recta).

*`pincher_p2/trayectoria.py` · L 33–51*

**`lineal(q0, destino)`.** Recta **cartesiana** del TCP: parte de `directa(q0)`, interpola x, y, z (y la inclinación por el camino angular corto) con la misma quíntica y resuelve la inversa en cada punto usando el punto anterior como semilla (continuidad). Si una articulación salta más de 0.35 rad entre puntos, lanza `SinSolucion("salto articular…")`: es un cambio de configuración. Se usa para bajar a la pieza y subir (recta en Z).

*`pincher_p2/trayectoria.py` · L 54–56*

**Verificaciones.** `altura_minima` devuelve la z más baja de codo, muñeca y TCP; `autocolision_trayectoria` el primer choque. `trocear(tray, 0.5)` agrupa los puntos en tramos de ≤ 0.5 s con tiempos relativos: la estación atiende `STOP` entre tramos. `interpolar(trozo, t)` interpola linealmente entre los dos puntos que rodean a `t`.

---

## 3. `pincher_p2/celda.py`

*`pincher_p2/celda.py` · L 11–22*

**`Puesto`.** `dataclass` con `nombre, radio, azimut, z, phi, altura_aprox, modo`. `pose(agarre, sobre)` devuelve `pose_polar(radio, azimut, z + agarre + sobre, phi)`: el TCP a `agarre` sobre el apoyo y, si `sobre > 0`, esa altura extra (aproximación).

*`pincher_p2/celda.py` · L 26–39*

**`Celda.__init__`.** Toma el diccionario del YAML: crea los puestos (`Puesto(n, **p)`), guarda piezas y recetas, `q_home` y `q_espera`, `z_min`, el mapa `entrega_por_receta` (respaldo) y la placa por defecto. La placa de cada pieza sale de `puesto_entrega` en `piezas` (unión → `entrega_1`, codo → 2, tee → 3, tubo → 4). Verifica que cada receta apunte a una placa que exista y llama a `validar()`.

*`pincher_p2/celda.py` · L 41–70*

**`validar()`: falla al arrancar, no a mitad del ciclo.** Para cada tipo de pieza: (1) calcula el valor de `gripper` al cerrar y comprueba que esté dentro del recorrido de la pinza; (2) que la pinza abierta sea más abierta que el agarre; (3) que los puestos existan y la entrada sea `acostado`; (4) para cada puesto de entrada y de entrega: altura de agarre sobre `z_min` y que **la inversa exista** en el agarre y en la aproximación (`inversa(...)` lanza `SinSolucion` si no); (5) que las recetas usen tipos válidos.

*`pincher_p2/celda.py` · L 86–99*

**`secuencia(receta, inventario)`.** `C0` devuelve todas las piezas del inventario ordenadas por tipo (`ValueError("lote vacío")` si no hay); las demás recetas devuelven su lista y comprueban que el inventario tenga **cantidad suficiente** de cada tipo (`material faltante`).

*`pincher_p2/celda.py` · L 105–112*

**Pinza.** `pinza_contacto(tipo)`: cada dedo queda a `ancho/2 + desfase_dedo_m` del eje; se convierte a `gripper` con `pinza_de_dedo`. `pinza_agarre(tipo)` = contacto − `apriete_rad` (cerrar = disminuir `gripper`): se «aprieta de más» para sujetar. `pinza_abierta()` = `abierta_rad` (1.20).

---

## 4. `pincher_p2/secuencia.py`

Máquina de estados **sin ROS**. Los estados son constantes de texto (`IDLE, READY, RUN, WAIT, FAULT, DONE`).

*`pincher_p2/secuencia.py` · L 19–22*

**`Falla(codigo, detalle)`.** Excepción con un código estandarizado. Toda falla sube por la pila hasta `_fallar`.

*`pincher_p2/secuencia.py` · L 26–38*

**`Estacion.__init__`.** Guarda `celda`, `robot` y `linea` (inyectados). Estado inicial `IDLE`; `zona_propia` es verdadero **solo mientras P2 puede ocupar la zona de transferencia**; `entrega_pendiente` guarda el `id` entregado y no confirmado; `contadores` (tomadas, entregadas, recibidas, colocadas, fallas, reintentos, kits); `parar` y `fin` son `threading.Event` (banderas seguras entre hilos).

*`pincher_p2/secuencia.py` · L 47–51*

**Utilidades.** `_evento` publica una línea del registro; `_estado(nuevo)` cambia el estado y **publica `/linea/e2/estado`** con receta, lote, `zona_p2`, alarma y contadores; `_chequear_parada` lanza `Falla("PARADA")` si `parar` está activo.

*`pincher_p2/secuencia.py` · L 58–68*

**`_ejecutar(tray)`: el único camino por el que se mueve el robot.** (1) Rechaza trayectorias que bajen de `z_minima`; (2) rechaza las que causan autocolisión; (3) las parte en tramos de `trozo_s` y, **antes de cada tramo**, revisa `STOP`; (4) `robot.mover(trozo)` devuelve `False` si no llegó → `PERDIDA_REFERENCIA`; (5) revisa `STOP` al final.

*`pincher_p2/secuencia.py` · L 73–82*

**`_ir_q_alto(q)`: no barrer la mesa.** Si la cintura cambia más de `GIRO_MIN_RAD` (0.03 rad): primero va a `recto = [q0[0], 0, 0, 0]` (sube y se endereza con la cintura quieta), luego gira a `[q[0], 0, 0, 0]` y solo entonces baja a `q`. `_ir_sobre(puesto, agarre)` calcula con `inversa` la pose de aproximación y llama a `_ir_q_alto`. `_recto(pose)` ejecuta `tr.lineal`. `_pinza(pos)` manda la pinza y falla si no responde. `_sujeta(tipo)`: hay pieza si la posición medida de la pinza supera a la comandada en `umbral_pieza_rad`.

*`pincher_p2/secuencia.py` · L 107–119*

**Órdenes.** `home()` rechaza si hay FAULT, si P2 tiene la zona o si hay RUN/WAIT; pasa a RUN (para que un `STOP` se atienda), va a `q_home` con `_ir_q_alto` y queda en READY; si falla → `_fallar`. `reset(condicion_segura)` solo sale de FAULT con confirmación; limpia `parar`, alarma, receta, zona, entrega pendiente, el buzón, anota `RESET`, **borra el lote** (tras una falla las cunas cambiaron) y va a IDLE. `stop()` activa `parar` y, si no estaba en RUN/WAIT/FAULT, falla de inmediato con `PARADA`. `fin_suave()` activa `fin`. `cargar_lote(lote)` acepta solo `estado == "CLASIFICADO"` con `lote` y `piezas`, y no durante RUN/WAIT.

*`pincher_p2/secuencia.py` · L 157–162*

**`_fallar(falla)`.** Guarda la alarma, suma a `fallas`, publica `/linea/e2/alarma`, escribe `FALLA` en el registro y pasa a `FAULT`. **No mueve el brazo**: queda quieto con torque.

*`pincher_p2/secuencia.py` · L 165–191*

**`ciclo(receta, max_kits)`.** Desde READY (o DONE sin zona propia): limpia `fin`, anota `INICIO_CICLO` y repite: `_esperar_lote()` → si `fin`, sale → `start(receta)` (si falla o hay `STOP`, termina en FAULT) → cuenta el kit, deja `receta = None`, pasa a READY → si `fin` o se alcanzó `max_kits`, sale. Termina con `CICLO_FIN` y READY. `_esperar_lote` espera un lote en tramos de 0.2 s atendiendo `STOP` y `FIN`, con plazo `timeout_lote_s`.

*`pincher_p2/secuencia.py` · L 208–243*

**`start(receta)`: un kit.** Si estaba en DONE vuelve a READY; exige READY y un lote (sin lote: evento `START_RECHAZADO`, **sin FAULT**). `celda.secuencia` da la lista de piezas (`ValueError` → `RECETA_INVALIDA` o `MATERIAL_FALTANTE`). Pasa a RUN, anota `INICIO_KIT` y, por cada pieza, `ident = f"{lote}-{n:02d}"`, `_tomar` y `_transferir`. Al final: HOME, publica `KIT_LISTO` con las piezas (`orientacion_ok: True` porque el Epson envió `COLOCADA`), anota `ciclo_s`, descarta el lote y pasa a DONE.

*`pincher_p2/secuencia.py` · L 245–262*

**`_tomar`.** Hasta `1 + reintentos_pick` intentos: abrir → sobre la cuna → recta al agarre → cerrar → recta a la aproximación → `_sujeta`. Si hay pieza: `tomadas += 1`, evento `PICK_OK`. Si no: `reintentos += 1`, `PICK_VACIO` y reintenta; agotados los intentos, `PICK_FALLIDO`.

*`pincher_p2/secuencia.py` · L 264–276*

**`_esperar(esperado, ident)`.** Pasa a WAIT y espera el acuse en tramos de 0.2 s (para atender `STOP`) hasta `timeout_epson_s`; `None` → `TRANSFERENCIA_BLOQUEADA`; si el Epson responde `FALLA` también; si todo bien, vuelve a RUN.

*`pincher_p2/secuencia.py` · L 278–307*

**`_transferir`: el protocolo, línea a línea.** (1) Si hay una entrega sin confirmar, falla. (2) Destino = placa de la receta, altura de agarre ahí. (3) `_ir_q_alto(q_espera)`: fuera de la zona compartida. (4) `SOLICITUD`. (5) `_esperar("LIBRE")`. (6) `zona_propia = True`. (7) `_ir_sobre(destino)`; si ya no sujeta, `PICK_FALLIDO`. (8) Recta al agarre, **abrir**, recta arriba, `q_espera`. (9) `zona_propia = False` y `entrega_pendiente = ident`. (10) `ENTREGADA`. (11) Espera `RECIBIDA`, `COLOCADA` y `ZONA_LIBRE` y suma contadores. (12) `TRANSFERENCIA_OK`.

---

## 5. `pincher_p2/nodo.py`

*`pincher_p2/nodo.py` · L 36–122*

**`RobotROS` (el robot visto desde ROS).**
- `__init__`: publicador de `/pincher/command` (`JointState`) y de `/pincher/profile_velocity` (`UInt32`); suscripción a `/joint_states` (cola 20) y, si `velocidad_servo > 0`, publica la velocidad una vez.
- `_cb_js`: guarda `nombre → posición` y la hora de la última muestra del brazo.
- `_leer(nombres)`: espera hasta 3 s una muestra **de menos de 0.5 s** con todos los nombres; si no, `Falla("PERDIDA_REFERENCIA", "no llegan /joint_states recientes")`.
- `_publicar`: arma el `JointState` con sello de tiempo, nombres y posiciones.
- `mover(trozo)`: publica `interpolar(trozo, t)` a **50 Hz** durante la duración del tramo; luego **verifica** con `/joint_states` hasta `espera_asentamiento_s`: éxito si el peor error ≤ `tolerancia_q_rad` (0.06) o, si el brazo ya está quieto (< 0.003 rad en 0.4 s), si ≤ `tolerancia_asentada_rad` (0.15) —con control P y gravedad hay error estacionario—; mientras espera re-publica el objetivo; al vencer devuelve `False` y guarda el peor error en `detalle_error`.
- `pinza(posicion)`: guarda la orden, publica solo `gripper` y espera 0.8 s.
- `posicion_pinza()`: en simulación **finge** la pieza (si se comandó cerrar devuelve la orden + `apriete_rad`); en real lee la posición medida.

*`pincher_p2/nodo.py` · L 125–158*

**`LineaROS`.** `CANALES` mapea cada canal a su tópico (`estado`, `alarma`, `kit`, `solicitud`, `registro`). `publicar(canal, datos)` convierte a JSON, guarda el último estado (para el latido), **agrega al CSV** si el canal es `registro` y publica `String`. `esperar` y `vaciar` delegan en el `Buzon`; `reloj` es `time.time`.

*`pincher_p2/nodo.py` · L 161–249*

**`NodoEstacion2.__init__`.** Declara parámetros (`config`, `simulacion`, `velocidad_servo`, `registro_csv`), carga el YAML y crea la `Celda`, el `RobotROS`, la `LineaROS` y la `Estacion`. Suscripciones: `/linea/orden`, `/linea/e1/lote`, `/linea/e2/epson/respuesta`; un temporizador de 1 s (`_latido`) re-publica el estado; y un **hilo trabajador** ejecuta las órdenes largas.

**Por qué un hilo trabajador.** Las callbacks de ROS no deben bloquearse. `START` puede durar minutos; por eso `_cb_orden` pone `START`, `HOME` y `RESET` en una `queue.Queue` y el hilo `_trabajador` las ejecuta una a una. `STOP` y `FIN` **no** pasan por la cola: se atienden de inmediato (`estacion.stop()` y `fin_suave()`), y el `MultiThreadedExecutor` de 4 hilos del `main` permite que lleguen mientras el trabajador está ocupado.

`_cb_orden` ignora `START/HOME/RESET` si la estación está en RUN/WAIT. `_trabajador` decide: `START` con `ciclo: true` → `estacion.ciclo(receta, max_kits)`; `START` → `fin.clear()` y `start(receta)`; `HOME` → `home()`; `RESET` → `reset(condicion_segura)` y, con `luego_home`, `home()`. Cualquier excepción inesperada deja la estación en FAULT.

---

## 6. `pincher_p2`: orden, buzón, protocolo, puente y simulador

*`pincher_p2/orden.py` · L 16–42*

**`orden.py`.** `construir(argv)` (sin ROS): `LOTE id tipo=n ...` → tópico `/linea/e1/lote` con `{"lote", "estado": "CLASIFICADO", "piezas"}`; `START receta [--ciclo [N]]` → `{"cmd":"START","receta":..,"ciclo":true,"max_kits":N}`; `RESET --seguro [--home]` → `condicion_segura` y `luego_home`. `main` crea el nodo `orden_hmi`, espera hasta 5 s a que alguien se suscriba, publica el JSON una vez y termina.

*`pincher_p2/buzon.py` · L 5–30*

**`buzon.py`.** Conjunto `_pendientes` de pares `(mensaje, id)` protegido con una `threading.Condition`. `recibir` agrega y avisa; `esperar(msg, id, timeout)` bloquea hasta que llegue `(msg, id)` **o** `("FALLA", id)` y devuelve el mensaje, `"FALLA"` o `None`. Así un acuse que llega antes de ser esperado no se pierde, y los de otro `id` se ignoran.

*`pincher_p2/protocolo_tcp.py` · L 15–19*

**`protocolo_tcp.py`.** `codificar` une los seis campos con `;` y agrega CR LF (y rechaza separadores dentro de un campo). `decodificar` acepta `MENSAJE;id` solo con mensajes válidos. `Ensamblador.agregar(bytes)` acumula en un buffer, separa por `\n`, quita `\r`, descarta buffers mayores a 1024 bytes y devuelve las líneas completas.

*`pincher_p2/puente_epson.py` · L 17–70*

**`puente_epson.py`.** Crea un servidor `socket.create_server((dirección, 2001))` y un hilo `_servir` que acepta **una** conexión (rechaza IPs distintas de `ip_epson` si se fijó). Cada línea recibida se `decodificar`→ se publica en `/linea/e2/epson/respuesta`. `_cb` (suscripción a `/solicitud`) codifica y hace `sendall` bajo un candado; si no hay Epson conectado, lo registra (la estación vencerá su plazo).

*`pincher_p2/simulador_linea.py` · L 9–51*

**`simulador_linea.py`.** Cada 3 s publica un lote `SIMnnn` con 2 uniones, 2 codos, 2 tees y 4 tubos (si la estación no está en RUN/WAIT). Al recibir `SOLICITUD` responde `LIBRE` tras 0.5 s; al recibir `ENTREGADA` responde `RECIBIDA` (1 s), `ZONA_LIBRE` (2 s) y `COLOCADA` (3 s). Con `falla_en_pieza = n`, responde `FALLA` a la pieza `n`. `_responder` usa un temporizador de un solo disparo.

---

## 7. `pincher_gazebo`: mapeo y puente de comandos

*`pincher_gazebo/mapeo.py` · L 35–48*

**`mapeo.py`.** Convierte un `JointState` parcial en `{articulación_gz: valor}`. Ignora valores no finitos; recorta el brazo a ±150° y la pinza a ±π/2; para `gripper` calcula `joint6 = joint7 = posicion_dedos(g)` con `−0.0265 − 0.008·g` limitada a [−0.04, −0.015]. `topico(j)` devuelve `/pincher/gz/<j>`.

*`pincher_gazebo/gz_command_bridge.py` · L 19–97*

**`gz_command_bridge.py` (nodo `pincher_gz_bridge`).** Crea un `Publisher<Float64>` por articulación (7); `/pincher/status`; suscripciones a `/pincher/command`, `/joint_states` (para mantener la posición) y `/pincher/profile_velocity` (se ignora con aviso); y los **tres servicios** del controlador real. `_on_command`: si hay parada o el torque está apagado, ignora; si no, `comandos(...)` y publica. `_srv_home` envía ceros; `_srv_stop` activa `parado`, apaga el torque y ordena **mantener** la última posición medida; `_srv_torque` actualiza el estado y mantiene la posición.

---

## 8. `pincher_gazebo/escena.py`

Lógica pura de la escena (sin ROS ni Gazebo). Devuelve **órdenes** (`teleport`, `esperar`, `attach`, `detach`) que ejecuta `escena_gz`.

*`pincher_gazebo/escena.py` · L 45–54*

**Funciones de apoyo.** `xy_puesto(cfg, nombre)` convierte radio/azimut a x, y; `modelos_de(cfg)` da `{modelo: tipo}`; `bandeja_entrada(cfg, tipo)` calcula centro, yaw, largo, ancho y las **ranuras** (posiciones de las piezas a lo largo del eje de la bandeja, separadas `paso_ranura_m`).

*`pincher_gazebo/escena.py` · L 58–66*

**`Pieza`.** `modelo`, `tipo`, `lugar` (reposicion, bandeja, cuna, sujeta, transferencia, nido, suelta), `sitio` (x, y, z donde debe estar en reposo), `ranura`, `desde` (desde cuándo está fuera de su sitio), `placa` e `ignorar_hasta`.

*`pincher_gazebo/escena.py` · L 70–82*

**`Escena.__init__`.** Crea una `Pieza` por modelo, el inventario inicial, un diccionario `real` (poses leídas de Gazebo) y hace el **reparto inicial** con `_plan(inventario, caida=0)`.

*`pincher_gazebo/escena.py` · L 105–150*

**`_plan(inventario, caida)`: reparto de piezas.** Para cada tipo: cuántas necesita (`n`), cuáles ya están bien (en cuna o bandeja), cuáles sobran (vuelven a reposición) y cuáles hay que traer; garantiza que **la cuna tenga una pieza** (pasa la primera de la bandeja o trae una); a las demás les asigna ranuras libres. Devuelve primero los `teleport` a reposición y luego los de destino, con `esperar(0.9)` entre piezas que llegan a la bandeja (llegan una a una).

*`pincher_gazebo/escena.py` · L 164–177*

**Eventos.** `nuevo_lote`: ignora si hay pieza sujeta o la estación está en RUN/WAIT, o si nada cambió; si no, suelta todo y reparte con caída de 15 mm. `soltar_libres`: `detach` de toda pieza no sujeta (seguro). `estacion(estado)` guarda el estado.

*`pincher_gazebo/escena.py` · L 179–208*

**`cerrar(tcp)`: el agarre.** Recorre las piezas en cuna o sueltas, usa la **pose real** (si no hay lectura y está suelta, no la agarra), descarta las **tumbadas** (inclinación > `inclinacion_max_deg`), mide la distancia horizontal TCP–pieza y exige `≤ radio_xy_m` y `tcp.z ≤ 0.018 + altura_max_m`. La mejor pasa a `sujeta`; devuelve `teleport` (la centra entre los dedos) y `attach`.

*`pincher_gazebo/escena.py` · L 210–224*

**`abrir(tcp)`.** Si había pieza: la libera; si el TCP está sobre una de las cuatro placas de entrega (`_placa_cercana`, radio doble), queda en `transferencia` y se recuerda como `ultima_entregada`; si no, `suelta` (cae por su peso). Devuelve `detach`. **No corrige la orientación**: la que traía de la trayectoria.

*`pincher_gazebo/escena.py` · L 238–256*

**`recibida()`.** El Epson confirmó: levanta la pieza 9 cm de su placa, espera 0.5 s y la deja caer 15 mm en la siguiente ranura del nido (`nido_usado`, cíclico).

*`pincher_gazebo/escena.py` · L 258–272*

**`retirar_entregadas()`.** Fin de kit o RESET: toda pieza en `nido`, `suelta` o `transferencia` (no sujeta) vuelve al almacén oculto con `detach` + teleport; reinicia `nido_usado`.

*`pincher_gazebo/escena.py` · L 274–290*

**`rellenar(tcp)`.** Para cada tipo sin pieza en cuna y con piezas en bandeja: si el TCP está a más de `liberar_m` de la cuna, pasa la primera de la bandeja a la cuna (el alimentador).

*`pincher_gazebo/escena.py` · L 293–298*

**Poses reales.** `actualizar_poses` guarda `(x, y, z, inclinación, t)`: la inclinación sale del cuaternión, `acos(1 − 2(qx² + qy²))` = ángulo entre el eje de la pieza y la vertical. `_pos_real` descarta lecturas de más de 3 s.

*`pincher_gazebo/escena.py` · L 306–340*

**`vigilar(tcp, t)`.** Para cada pieza con lectura reciente que no esté sujeta ni en periodo de gracia: si tiene sitio, está «fuera» si se desvió > `tolerancia_xy_m`, bajó 20 mm o se inclinó > 35°; si es `suelta`, solo si cayó de la mesa (`z < −0.03` o fuera de ±0.9/±0.7 m). Si el brazo está a menos de `brazo_cerca_m` y bajo 12 cm, **espera** (la está manipulando). Cuando lleva `reposo_s` fuera de sitio, la recoloca (`teleport` a su sitio o a reposición) y le da 3 s de gracia.

---

## 9. `pincher_gazebo/escena_gz.py` y `poses.py`

*`pincher_gazebo/escena_gz.py` · L 38–42*

**`comando_set_pose`.** Arma la línea `gz service -s /world/<mundo>/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 --req 'name: "..." position {...} orientation {w: 1}'`. La orientación identidad deja la pieza vertical.

*`pincher_gazebo/escena_gz.py` · L 46–76*

**`EscenaGz.__init__`.** Lee `escena.yaml`, crea `Escena`, una cola de órdenes y un `RLock`; un publicador `Empty` de `attach` y de `detach` **por pieza**; un `tf2_ros.Buffer` con `TransformListener` (para ubicar el TCP en `world`); suscripciones a `/pincher/command`, `/linea/e1/lote`, `/linea/e2/estado`, `/linea/e2/epson/respuesta` y `/linea/e2/kit`; temporizadores de 0.25 s (rellenar), 2 s (soltar libres) y 1 s (vigilar); el `LectorPoses`; y un **hilo trabajador** que ejecuta la cola.

*`pincher_gazebo/escena_gz.py` · L 88–100*

**Agarre y soltado.** `_cb_comando` busca `gripper` en el mensaje: si el valor es menor que `gripper_cerrado_bajo_rad` (0.30) y no hay un temporizador pendiente, arranca un `threading.Timer` de `espera_cierre_s` (los dedos tardan en cerrar) que llamará `_cerrar`; si es mayor, **cancela** el temporizador y llama `escena.abrir`. `_tcp()` consulta TF `world → gripper_bar`.

*`pincher_gazebo/escena_gz.py` · L 114–123*

**Callbacks de la línea.** `_cb_lote` solo reacciona a `estado == "CLASIFICADO"`; `_cb_estado` guarda el estado y, al pasar a IDLE desde otro (RESET), retira lo entregado a los 6 s; `_cb_kit` con `KIT_LISTO` retira el nido tras `retiro_nido_s` (4 s); `_cb_epson` con `RECIBIDA` llama `escena.recibida`.

*`pincher_gazebo/escena_gz.py` · L 174–180*

**Ejecución de órdenes.** `_con(accion, *args)` ejecuta una acción de la escena bajo el candado y envía sus órdenes. `_ejecutar`: los `detach` se publican de inmediato; `teleport` y `attach` van a la **cola** para cumplirse en orden. `_trabajador` (hilo): `esperar` duerme; `attach` espera 0.3 s (que Gazebo aplique el `set_pose` anterior) y publica; `teleport` corre `gz service set_pose` con `subprocess.run` y avisa si falla.

*`pincher_gazebo/poses.py` · L 19–62*

**`poses.py`.** `gz topic -e` imprime mensajes `Pose_V` en **texto de protobuf**. `AnalizadorPoses.linea(texto)` es un analizador por líneas con una profundidad de llaves: al abrir `pose {` empieza un registro; `name`, `position {x y z}` y `orientation {x y z w}` llenan el registro (los campos en 0 no aparecen, de ahí los `.get(k, 0.0)`); al cerrar el bloque devuelve `(nombre, (x, y, z, qx, qy, qz, qw))`.

*`pincher_gazebo/poses.py` · L 65–102*

**`LectorPoses` (hilo).** Mantiene abierto `gz topic -e -t /world/<mundo>/dynamic_pose/info` con `subprocess.Popen`, filtra los modelos de las piezas y cada `periodo_s` (0.5 s) entrega el diccionario acumulado por *callback*. Si el proceso muere (Gazebo aún no arrancó), reintenta a los 2 s.

---

## 10. `pincher_gazebo/mundo.py`

*`pincher_gazebo/mundo.py` · L 192–227*

**`escena_sdf(cfg)`.** Construye el texto SDF de los modelos: un modelo estático `soportes` (cunas, placas, bandejas, almacén oculto, nido), el Epson (`_epson_t3`) y un modelo por pieza (`_cuerpo_pieza`). Las posiciones iniciales de las piezas son las del **reparto inicial** de `Escena`. `generar` inserta ese fragmento antes de `</world>` del mundo base y `main` escribe `worlds/escena.sdf`.

*`pincher_gazebo/mundo.py` · L 166–189*

**`_cuerpo_pieza`.** Calcula la inercia de un cilindro (`ixx = m(3r²+h²)/12`, `izz = m r²/2`), pone el centro de masa en `−0.35·h`, `velocity_decay` lineal 0.05 y angular 0.3, colisión cilíndrica con `mu = mu2 = 1.2` y el visual de `_visuales` (cilindros y esferas que distinguen codo y tee sin colisión).

---

## 11. `pincher_gestos`

*`pincher_gestos/dedos.py` · L 24–38*

**`dedos.abiertos(puntos, aspecto, margen=1.08)`.** Recibe 21 puntos normalizados. Para el **pulgar** compara la distancia punta(4)–base del meñique(17) con la de su MCP(2)–base del meñique; si la punta está más lejos (×1.08), está extendido. Para índice, medio, anular y meñique compara punta–muñeca contra PIP–muñeca. `aspecto` (ancho/alto) evita deformar las distancias. `conteo`, `patron` (texto de cinco 0/1) y `estado_desde_texto` (gesto escrito a mano, para pruebas) completan el módulo.

*`pincher_gestos/detector.py` · L 25–64*

**`detector.py`.** `asegurar_modelo` devuelve la ruta del `.task` o lo descarga (con un mensaje claro si falla). `DetectorManos.__init__` importa `cv2` y `mediapipe` (error legible si faltan), crea `HandLandmarkerOptions` en `RunningMode.VIDEO` (o `IMAGE`) con `num_hands` y las tres confianzas. `detectar(bgr)` convierte a RGB, envía la imagen con marca de tiempo creciente en milisegundos (`detect_for_video`) y devuelve `[(21 puntos (x, y, z), 'Left'|'Right')]`.

*`pincher_gestos/fuentes.py` · L 21–119*

**`fuentes.py`.** `tipo_de_fuente` clasifica el texto (`"0"` → cámara; `http(s)/rtsp` → URL; extensión de imagen → imagen; otro → video). `Fuente` abre con `cv2.VideoCapture`; para cámara y URL lanza el hilo `_bombear` que lee continuamente y **guarda solo el último fotograma** (con `CAP_PROP_BUFFERSIZE = 1`) y calcula los fps con promedio móvil. `esperar_nuevo(timeout)` bloquea con una `Condition` hasta que llegue un fotograma que no se haya entregado; `leer()` descarta fotogramas de más de `caduca_s`.

*`pincher_gestos/decision.py` · L 56–104*

**`decision.py`.** `reglas_desde_config` lee `por_patron` y `por_conteo` del YAML y valida (patrón de cinco 0/1; conteo 0–5; orden válida; `START` exige receta). `Interprete.clave(estado)` elige la regla: el **patrón gana al conteo**. `actualizar(t, estado)` es el corazón: mantiene `candidata` y `desde`; un cambio de gesto debe durar `tolerancia_s` para contar (los parpadeos no reinician); se **arma** al adoptar un gesto nuevo o al bajar la mano; dispara solo si `t − desde ≥ retencion_s`, y (salvo `STOP`) si pasó `enfriamiento_s` desde la última orden; al disparar se **desarma** hasta que cambie el gesto. `progreso(t)` da la fracción (0–1) de la retención para la barra de la imagen.

*`pincher_gestos/nodo.py` · L 44–233*

**`nodo.py`.** `__init__`: declara los parámetros (`fuente` con tipado dinámico para aceptar `0` o texto), carga `gestos.yaml`, crea el `Interprete`, y si la fuente no es `ninguno` crea `Fuente`, `DetectorManos` y el `VisorWeb`; publicadores `/linea/orden`, `/gestos/estado`, `/gestos/imagen`; suscripción `/gestos/simulado`; un temporizador (`ciclo_hz`) y el hilo de detección. `_detectar_siempre` (hilo): espera fotograma → reduce a `ancho_max` → detecta → `abiertos` → guarda un `SimpleNamespace` con el resultado (bajo candado); cualquier excepción solo se informa y se reintenta. `_estado_actual` entrega el gesto simulado (si existe) o el último resultado **vigente** (< 1 s). `_ciclo_seguro` (cada 1/30 s): consulta al `Interprete`, publica `/gestos/estado`, **publica la orden** si `enviar` y se acaba de disparar, y cada `fps_imagen` anota y publica la imagen (ROS, navegador y, si se pide, ventana). `main` reintenta `spin` si un callback falla y cierra todo ordenadamente.

*`pincher_gestos/visor_web.py` · L 14–61*

**`visor_web.py`.** Un `ThreadingHTTPServer`; `GET /video` envía `multipart/x-mixed-replace; boundary=frame` y, mientras el visor viva, escribe cada JPEG nuevo (espera con una `Condition`); cualquier otra ruta devuelve una página con `<img src='/video'>`. `publicar(jpg)` incrementa un contador y despierta a los clientes.

---

## 12. Launch files

*`pincher_p2/launch/estacion2.launch.py` · L 1–24*

**`estacion2.launch.py`.** Declara los argumentos `simulacion`, `sim_linea` y `puente_epson`; lanza `estacion` (con `simulacion` convertido a `bool` por `ParameterValue`), `simulador_linea` con `IfCondition(sim_linea)` y `puente_epson` con `IfCondition(puente_epson)`.

*`pincher_gazebo/launch/gazebo.launch.py` · L 1–88*

**`gazebo.launch.py`.** Ver el paso a paso en el [README, sección 6.3](../README.md#63-simulación-en-gazebo-paso-a-paso). Detalles: `PythonExpression` elige el mundo según `escena`; dos `IncludeLaunchDescription` de `gz_sim.launch.py` (con y sin ventana, `IfCondition`/`UnlessCondition`); el `parameter_bridge` principal con `remappings` para renombrar el estado a `/joint_states`.

*`pincher_gazebo/launch/bringup.launch.py` · L 1–49*

**`bringup.launch.py`.** `OpaqueFunction` lee `modo` en tiempo de ejecución y devuelve el `IncludeLaunchDescription` correspondiente (Gazebo o el sistema del controlador con `use_hardware` verdadero/falso).

*`pincher_gestos/launch/gestos.launch.py` · L 1–28*

**`gestos.launch.py`.** Una tabla de argumentos con su descripción y tipo; `ParameterValue(..., value_type=...)` evita que `fuente:=0` llegue como entero; `respawn=True, respawn_delay=2.0` reinicia el nodo si el proceso muere.
