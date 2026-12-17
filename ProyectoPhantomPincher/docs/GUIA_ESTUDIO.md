# Guía de estudio unificada — Laboratorio 5 y Proyecto (Estación 2)

**Para: David Felipe Ruiz Reyes.** Esta guía te habla a ti. La idea es que puedas contestar **cualquier pregunta de detalle** sobre lo que se hizo: qué hay en cada archivo, dónde se define cada cosa en el xacro, cómo se creó o descargó cada nodo, cómo se modifica y por qué funciona. Está escrita para leerse de arriba abajo una vez y luego usarse como consulta.

> Cómo estudiarla: (1) lee las secciones 1 a 3 enteras; (2) abre el repositorio y **localiza tú mismo** cada archivo que nombro; (3) practica las preguntas de la sección 10 respondiendo en voz alta antes de leer la respuesta; (4) ensaya la sección 9 (modificar cosas) en el computador, porque esa es la que más se pregunta en una sustentación.

## Contenido

1. [El mapa mental en un minuto](#1-el-mapa-mental-en-un-minuto)
2. [ROS 2 en diez ideas](#2-ros-2-en-diez-ideas)
3. [Laboratorio 5: qué hiciste y dónde está](#3-laboratorio-5-qué-hiciste-y-dónde-está)
4. [El xacro: dónde se define cada cosa](#4-el-xacro-dónde-se-define-cada-cosa)
5. [Nodos: cuáles creaste, cuáles descargaste y cómo se definen](#5-nodos-cuáles-creaste-cuáles-descargaste-y-cómo-se-definen)
6. [Gazebo: cómo se crea todo](#6-gazebo-cómo-se-crea-todo)
7. [Proyecto: la estación 2 por dentro](#7-proyecto-la-estación-2-por-dentro)
8. [Gestos, visión y red](#8-gestos-visión-y-red)
9. [Recetario: cómo modificar cosas](#9-recetario-cómo-modificar-cosas)
10. [Preguntas tipo sustentación (con respuesta)](#10-preguntas-tipo-sustentación-con-respuesta)
11. [Lo que NO está verificado y cómo decirlo](#11-lo-que-no-está-verificado-y-cómo-decirlo)
12. [Números y comandos para tener en la cabeza](#12-números-y-comandos-para-tener-en-la-cabeza)

---

## 1. El mapa mental en un minuto

Hay **dos entregas** que comparten el mismo robot y el mismo truco central:

| | Laboratorio 5 | Proyecto (estación 2) |
|---|---|---|
| Qué es | Cinemática del Pincher: 14 actividades con la herramienta `lab5` | Una estación de una línea: el Pincher entrega piezas al Epson |
| Paquetes tuyos | `pincher_lab5`, `pincher_gazebo` | `pincher_p2`, `pincher_gazebo` (con la escena), `pincher_gestos` |
| Paquetes descargados (LabSIR, guía 06) | `pincher_control` (con offsets del cero y reintentos del bus), `pincher_description` | los mismos |
| Workspace | `~/lab5_ws` | `~/proyecto_ws` (**nunca** los dos a la vez) |
| Cómo habla con el robot | publica `/pincher/command`, lee `/joint_states` | exactamente igual |

**El truco central:** la interfaz con el robot son **dos tópicos**: `/pincher/command` (posiciones objetivo en radianes) y `/joint_states` (posiciones medidas). Quien está al otro lado puede ser Gazebo (`pincher_gz_bridge`), el robot real (`pincher_controller`) o RViz sin hardware. Por eso el código del laboratorio y de la estación **no cambia** entre simulación y robot real. Si te preguntan «¿cómo pasan a robot real?» la respuesta es: *lanzamos otro launch; el código no se toca*.

**Las tres capas del proyecto:**

1. **Lógica pura (sin ROS):** `cinematica.py`, `trayectoria.py`, `celda.py`, `secuencia.py`, `escena.py`. Se prueba con `pytest`.
2. **Nodos ROS 2 que envuelven la lógica:** `nodo.py` (`estacion`), `escena_gz.py`, `puente_epson.py`, `gestos`.
3. **Simulación y hardware:** el xacro, el mundo de Gazebo, los puentes y el controlador Dynamixel.

---

## 2. ROS 2 en diez ideas

1. **Nodo:** un programa que hace una cosa (`rclpy.node.Node`). Ejemplo: `estacion2_p2`.
2. **Tópico:** canal con nombre y tipo. Un nodo **publica**, otros se **suscriben**. Es continuo y de uno a muchos.
3. **Mensaje:** el tipo de dato. `sensor_msgs/JointState` (nombres, posiciones...), `std_msgs/String` (texto; nosotros mandamos JSON), `std_msgs/Float64`, `std_msgs/Empty`.
4. **Servicio:** pregunta y respuesta (`Trigger`, `SetBool`). Para acciones puntuales: HOME, parar, torque.
5. **Parámetro:** configuración de un nodo (`motor_model`, `simulacion`). Se pasa con `-p nombre:=valor` o en el launch.
6. **Launch:** un `.launch.py` que arranca varios nodos con sus parámetros.
7. **Paquete:** carpeta con `package.xml` y `setup.py`. Se compila con `colcon build`.
8. **Workspace:** carpeta con `src/`. `source install/setup.bash` lo activa en esa terminal.
9. **TF:** árbol de marcos (`world → link0 → ... → gripper_bar`) que publica `robot_state_publisher` a partir del URDF y `/joint_states`.
10. **URDF/xacro:** descripción del robot; xacro agrega variables y macros. Gazebo lo usa para crear el modelo.

**Qué se ve en un nodo Python (los cinco movimientos que se repiten en todo el código):**

```python
rclpy.init()                                   # 1. iniciar
class MiNodo(Node):                            # 2. clase que hereda de Node
    def __init__(self):
        super().__init__('mi_nodo')            # 3. nombre del nodo
        self.pub = self.create_publisher(String, '/topico', 10)      # publicar
        self.create_subscription(String, '/otro', self.callback, 10) # suscribirse
        self.create_timer(1.0, self.cada_segundo)                    # temporizador
        self.create_service(Trigger, '/srv', self.atender)           # servicio
rclpy.spin(nodo)                               # 4. atender callbacks
rclpy.shutdown()                               # 5. cerrar
```

---

## 3. Laboratorio 5: qué hiciste y dónde está

### 3.1 Mapa de archivos (`pincher_lab5/pincher_lab5/`)

| Archivo | Para qué sirve | Funciones/clases que debes conocer |
|---|---|---|
| `kinematics.py` | Modelo del robot | `DH_TABLE`, `dh_matrix`, `fk`, `fk_points`, `ik`, `ik_all`, `autocolision` |
| `trajectories.py` | Perfiles de movimiento | `blend` (lineal/cúbica/quíntica), `interpolate`, `sequential`, `sinusoid`, `smoothness` (velocidad, aceleración, jerk) |
| `limits.py` | Seguridad | `Limits.check_q`, `check_trajectory`, `SafetyError`, `load_limits`, `load_offsets` |
| `runner.py` | Ejecutar una trayectoria | `run_trajectory`, `_play`, `go_to`, `hold`, `Log`, `error_metrics` |
| `clients.py` | Hablar con ROS o con el simulador | `RosClient`, `SimClient` |
| `activities.py` | Las actividades | `mover_articulacion`, `calibrar`, `configuraciones`, `secuencial_vs_simultaneo`, `interpolacion`, `senoidal`, `tabla_fk`, `cinematica_inversa`, `teach`, `repetir`, `dibujar`, `coreografia` |
| `figures.py` | Dibujo | `shape_strokes`, `to_cartesian`, `densify`, `plan_drawing` |
| `choreo.py` | Coreografía | `POSES`, `keyframes`, `sample`, `build` |
| `cli.py` | Línea de comandos | subcomandos de `lab5` |
| `config/limites.yaml`, `calibracion.yaml`, `poses_teach.yaml` | Datos | límites, offsets y poses |

### 3.2 Cómo se registra `lab5` como comando

En `pincher_lab5/setup.py`: `entry_points={'console_scripts': ['lab5 = pincher_lab5.cli:main']}`. Eso crea el ejecutable `lab5`, que se invoca como `ros2 run pincher_lab5 lab5 ...`. Los YAML se instalan en `share/pincher_lab5/config/` (`data_files`) y `limits.config_dir()` los encuentra.

### 3.3 Cinemática: lo que tienes que poder escribir en el tablero

**Dimensiones:** d1 = 89.45 mm, L2 = √(31.5² + 101²) = 105.8 mm, L3 = 101 mm, L4 = 119 mm, β = atan2(101, 31.5) = 72.68°.

**Tabla DH** (clásica): (θ, d, a, α) = (q1, 89.45, 0, −90°), (q2 − β, 0, 105.8, 0), (q3 + β, 0, 101, 0), (q4, 0, 119, 0).

**Por qué `q2 − β` y `q3 + β`:** el brazo superior no es vertical con q2 = 0, está inclinado β (por el desplazamiento de 31.5 mm del codo). Los desfases β y −β se compensan para que con todos los q = 0 el brazo quede **horizontal** extendido: TCP en (251.5, 0, 190.5) mm.

**Directa:** T = T1·T2·T3·T4; la posición es la columna 4. Orientación: roll = 0, pitch = q2 + q3 + q4, yaw = q1 (las tres últimas son paralelas).

**Inversa (cinco pasos):** (1) q1 = atan2(y, x); (2) retroceder L4 para hallar el centro de la muñeca; (3) ley de cosenos para el ángulo del brazo superior (dos soluciones: codo arriba/abajo); (4) ángulo del antebrazo con atan2; (5) q2 = β − θ2, q3 = −θ3 − q2, q4 = φ − q2 − q3. Si d > L2 + L3 → inalcanzable. Con los límites actuales, codo abajo queda siempre fuera de rango.

**Verificación que puedes citar:** FK de las 5 configuraciones coincide con la composición de transformaciones del xacro (diferencia máx. 10⁻¹⁶ m en 2000 poses); ida y vuelta FK→IK→FK con 3000 poses, diferencia < 10⁻⁹.

### 3.4 Actividades: una frase y un número por cada una

| # | Qué haces | Comando | Resultado que puedes citar (simulador) |
|---|---|---|---|
| 2 | Identificar articulaciones | `lab5 identificacion` | IDs 1–5, centro 512 (AX-12A) / 2048 (XL430) |
| 3 | Medir dimensiones | `scripts/medidas_stl.py` | Alcance horizontal 326 mm |
| 4 | Mover una articulación (quíntica, ≥ 3 posiciones) | `lab5 articulacion codo --angulos=-30,0,30,45` | Error ≤ 0.13° |
| 5 | Calibrar cero | `lab5 calib todas --manual --guardar` | Recupera los offsets ocultos (1.2°, −0.8°, 1.5°, −2.0°) |
| 6 | Límites seguros | `config/limites.yaml` | ±120° cintura, ±100° resto; z mínima 15 mm |
| 7 | 5 configuraciones simultáneas | `lab5 configs` | Todas seguras; el TCP más bajo, 34.1 mm |
| 8 | Secuencial vs simultáneo | `lab5 secuencial` | 6.95 s contra 15.14 s |
| 9 | Interpolación | `lab5 interpolacion` | Quíntica: menor jerk que la cúbica |
| 10 | Senoidal (A = 10°, 20°; f = 0.1, 0.25 Hz) | `lab5 senoidal codo` | RMSE de 0.32° a 1.54° |
| 11 | Cinemática directa | `lab5 fk` | (251.5, 0, 190.5) para q = 0 |
| 12 | Cinemática inversa | `lab5 ik --ejecutar` | Punto a 350 mm: inalcanzable |
| 13 | Teach and repeat | `lab5 teach`, `lab5 play` | 8 poses en `poses_teach.yaml` |
| 14 | Dibujo de figuras | `lab5 figura triangulo` | Triángulo 526 puntos, 10.5 s |
| 15 | Coreografía | `lab5 dance --bpm 90` | 52 s a 90 BPM |

(Los valores *robot real* los llenas tú en el laboratorio: las tablas están vacías a propósito.)

### 3.5 Por qué cada decisión (te las van a preguntar)

- **¿Por qué quíntica?** Velocidad y aceleración cero en los extremos: sin tirones, menor jerk. La cúbica solo anula la velocidad; la lineal salta de 0 a la velocidad final.
- **¿Por qué velocidad pico 1.875·Δ/T?** Es el máximo de la derivada de 10s³ − 15s⁴ + 6s⁵ (en s = 0.5).
- **¿Por qué el offset se suma al comando?** `q_comando = q_deseado + offset`; el offset es el promedio del error medido en la calibración.
- **¿Por qué verificar antes de mover?** Porque un error de IK o de límites en el robot real puede dañarlo. `check_trajectory` revisa **todas** las muestras antes de enviar la primera.
- **¿Por qué autocolisión con cinemática y no con Gazebo?** El xacro original no trae colisiones; Gazebo no la detectaría.
- **¿Por qué `Ctrl+C` no manda a HOME?** Porque HOME a ciegas puede chocar; se queda quieto y tú decides.

---

## 4. El xacro: dónde se define cada cosa

Hay **dos** xacro: el de la guía (`pincher_description/urdf/robot.xacro`) y el de Gazebo (`pincher_gazebo/urdf/pincher_gz.urdf.xacro`, el mismo + física). Si te preguntan «¿dónde se define X?», usa esta tabla.

| Pregunta | Dónde | Qué buscar |
|---|---|---|
| ¿Longitudes de los eslabones? | `robot.xacro`, inicio | `<xacro:property name="L1" ...>` hasta `Lm` |
| ¿Cómo se usan esas variables? | en cualquier atributo | `${L2}`, `${-atan2(L2,Lm)}`, `${pi/2}` |
| ¿Quién es la raíz? | `robot.xacro` | `<link name="world"/>` y `joint_world` (fixed) hacia `link0` |
| ¿Dónde se define una articulación? | `<joint name="elbow" type="revolute">` | `origin`, `axis`, `limit` |
| ¿Límites articulares del modelo? | `<limit lower upper effort velocity>` | ±150° (±π/2 para la pinza) |
| ¿Qué articulación es el TCP? | `joint4` (fixed) → `gripper_bar` | el TCP es el origen de `gripper_bar` |
| ¿Cómo se abren los dedos? | `gripper` (revolute) + `joint6`, `joint7` (prismatic) | en `robot.xacro` con `<mimic>`; en Gazebo sin mimic |
| ¿Dónde están las mallas? | `visual_mesh_or_box` y `pincher_description/meshes/*.stl` | escala `0.001` (mm→m) |
| ¿Cómo se ve sin mallas? | argumento `use_meshes:=false` | la macro dibuja cajas |
| ¿Masa e inercia? | `pincher_gz.urdf.xacro`, `<inertial>` por link | no existe en `robot.xacro` |
| ¿Amortiguamiento? | `<dynamics damping>` en cada joint (Gazebo) | 0.1 y 0.02 |
| ¿Controladores PID de Gazebo? | `pincher_gz.urdf.xacro`, bloque `<gazebo>` al final | siete `JointPositionController` |
| ¿Quién publica `/joint_states` en Gazebo? | plugin `JointStatePublisher` | + `ros_gz_bridge` que lo renombra |
| ¿Colisión de los dedos? | macro `colision_dedo` (solo `escena:=true`) | caja 55×16×29 mm, μ = 1.0 |
| ¿Cómo agarra las piezas? | macro `soldadura` (10 plugins `DetachableJoint`) | `initial_attach=false` |
| ¿Dónde está la mesa y la gravedad? | **no en el xacro**: `pincher_gazebo/worlds/pincher_world.sdf` | `<model name="mesa">`; gravedad por defecto |
| ¿Dónde están las piezas, cunas, bandejas? | **no en el xacro**: `worlds/escena.sdf` (generado) | `config/escena.yaml` + `mundo.py` |

**Cómo se lee un joint (ejemplo, el codo):**

```xml
<joint name="elbow" type="revolute">                       <!-- nombre y tipo -->
  <origin xyz="${Lm} ${-L2} 0.0" rpy="0 0 ${-atan2(L2,Lm)}"/>  <!-- dónde está respecto al link2 (padre) -->
  <parent link="link2"/> <child link="link3"/>             <!-- quién es el padre y quién el hijo -->
  <axis xyz="0 0 1"/>                                      <!-- gira alrededor de z -->
  <limit lower="${-150*pi/180}" upper="${150*pi/180}" effort="4.0" velocity="2.0"/>
</joint>
```

**Cómo modificar el xacro (y cuándo recompilar):** con `colcon build --symlink-install` el `.xacro` queda **enlazado**; basta con editarlo y relanzar (el launch vuelve a ejecutar `xacro`). Si agregas archivos nuevos (una malla nueva) sí hay que recompilar para que se instalen.

**Ejemplos que te pueden pedir:**
- *Hacer el antebrazo más largo:* cambia `L3` en **los dos** xacro y en `cinematica.py`/`kinematics.py` (`L3`); si no, FK/IK dejan de coincidir con el modelo.
- *Cambiar el color:* `<material name="pincher_black"><color rgba="..."/>`.
- *Más rigidez en el hombro en Gazebo:* sube `p_gain` del `JointPositionController` de `shoulder` (y revisa el `d_gain` para que no oscile).
- *Otra malla:* reemplaza el STL en `meshes/` conservando el nombre, o cambia `mesh="..."` en el `link`.

---

## 5. Nodos: cuáles creaste, cuáles descargaste y cómo se definen

### 5.1 Quién es quién

| Nodo | ¿Creado por ti? | Dónde está | Cómo se instaló |
|---|---|---|---|
| `pincher_lab5` (`RosClient`) | **Sí** | `pincher_lab5/clients.py` | `colcon build` |
| `estacion2_p2` | **Sí** | `pincher_p2/nodo.py` | `colcon build` |
| `simulador_linea`, `orden_hmi`, `puente_epson` | **Sí** | `pincher_p2/` | `colcon build` |
| `pincher_gz_bridge`, `escena_gz` | **Sí** | `pincher_gazebo/` | `colcon build` |
| `gestos` | **Sí** | `pincher_gestos/nodo.py` | `colcon build` |
| `pincher_controller`, `pincher_gui`, `dynamixel_scanner` | **Descargados** (LabSIR, guía 06) | `pincher_control/` | Vienen en el repositorio, con dos cambios en `control_servo.py` y `dynamixel_profiles.py` (`joint_offsets_rad` y reintentos); el nodo usa `ros-lyrical-dynamixel-sdk` (apt) |
| `robot_state_publisher` | Descargado (apt) | `ros-lyrical-robot-state-publisher` | `rosdep`/`apt` |
| `ros_gz_bridge` (`parameter_bridge`), `ros_gz_sim create` | Descargado (apt) | `ros-lyrical-ros-gz` | `apt` |
| `rviz2` | Descargado (apt) | `ros-lyrical-rviz2` | `apt` |
| Gazebo Jetty | Descargado (apt) | llega con `ros-lyrical-ros-gz` | `apt` |
| Modelo `hand_landmarker.task` | Descargado (Google) | `~/.cache/pincher_gestos/` | `instalar_gestos.sh` (`wget`) |
| `mediapipe`, `opencv` | Descargados (pip) | `site-packages` | `pip install --break-system-packages mediapipe` |

**Regla para responder:** *lo que está en `ros2_ws/src/pincher_p2`, `pincher_gazebo`, `pincher_gestos` y `pincher_lab5` lo escribimos nosotros; lo demás lo descargamos.* (Del xacro y las mallas: partimos de los de LabSIR y el xacro de Gazebo lo derivamos sin cambiar la geometría.)

### 5.2 Cómo se define un nodo (receta)

1. **Clase** en un `.py` que hereda de `Node` y llama `super().__init__('nombre')`.
2. **`main()`** con `rclpy.init()`, crear el nodo, `spin`, `shutdown`.
3. **Entry point** en `setup.py`: `'estacion = pincher_p2.nodo:main'` → crea el ejecutable `estacion`.
4. **`package.xml`** con las dependencias (`rclpy`, `std_msgs`, ...).
5. **`colcon build`** y `source install/setup.bash`.
6. **Ejecutar:** `ros2 run pincher_p2 estacion` o desde un launch (`Node(package='pincher_p2', executable='estacion')`).

**Dónde se define el nombre del nodo** (distinto del nombre del ejecutable): dentro del código, `super().__init__("estacion2_p2")`. Por eso `ros2 node list` muestra `/estacion2_p2` aunque el ejecutable se llame `estacion`.

### 5.3 Qué hace cada nodo propio (una línea y qué lo dispara)

| Nodo | Entradas | Salidas | Lo dispara |
|---|---|---|---|
| `estacion2_p2` | `/linea/orden`, `/linea/e1/lote`, `/linea/e2/epson/respuesta`, `/joint_states` | `/pincher/command`, `/linea/e2/*` | Una orden (`START`...) que el hilo trabajador ejecuta |
| `simulador_linea` | `/linea/e2/epson/solicitud`, `/linea/e2/estado` | `/linea/e1/lote`, `/linea/e2/epson/respuesta` | Temporizador (lote cada 3 s) y solicitudes |
| `puente_epson` | `/linea/e2/epson/solicitud`, TCP | `/linea/e2/epson/respuesta`, TCP | Mensajes y líneas TCP |
| `pincher_gz_bridge` | `/pincher/command`, `/joint_states` | `/pincher/gz/*`, servicios | Cada comando |
| `escena_gz` | `/pincher/command`, `/linea/*`, TF | `/pincher/<pieza>/attach|detach`, `set_pose` | Pinza que cierra o abre; lotes; `KIT_LISTO` |
| `gestos` | cámara, `/gestos/simulado` | `/linea/orden`, `/gestos/estado`, `/gestos/imagen` | Gesto mantenido |

---

## 6. Gazebo: cómo se crea todo

Si te piden «explica la simulación de principio a fin», este es el hilo:

1. **`ros2 launch pincher_gazebo bringup.launch.py modo:=gazebo escena:=true`** incluye `gazebo.launch.py`.
2. **Mundo:** `gz sim -r escena.sdf`. El mundo base (`pincher_world.sdf`) define el motor de física (DART, paso 1 ms), tres plugins de sistema (`Physics`, `UserCommands`, `SceneBroadcaster`), una luz y la **mesa** (caja estática, cara superior en z = 0).
3. **Gravedad:** viene por defecto en SDF (0, 0, −9.8). No la escribimos; por eso lo que no es `static` cae.
4. **Escena:** el generador `mundo.py` lee `escena.yaml` y escribe `escena.sdf`: cunas, placas, bandejas, almacén oculto, nido, Epson y 10 piezas. Cada pieza es un **cuerpo rígido** con masa, inercia, fricción 1.2, centro de masa bajo y colisión cilíndrica.
5. **Robot:** `xacro pincher_gz.urdf.xacro escena:=true` → `robot_state_publisher` → `ros_gz_sim create -topic robot_description -name pincher`.
6. **Controladores:** siete `JointPositionController` (PID) escuchan `/pincher/gz/<articulación>`.
7. **Puentes:** `ros_gz_bridge` traduce `/clock`, `/joint_states` y `/pincher/gz/*` (y `attach`/`detach` de las piezas).
8. **Nuestro puente:** `pincher_gz_bridge` convierte `/pincher/command` en `/pincher/gz/*` y reparte `gripper` a `joint6` y `joint7`.
9. **La escena viva:** `escena_gz` observa la pinza (agarre), los lotes (reposición) y las poses reales (vigilancia).

**Funciones de Gazebo que usamos y cómo se hace cada una:**

| Quiero... | Cómo lo hacemos |
|---|---|
| **Teletransportar un objeto** | Servicio `set_pose` de Gazebo: `gz service -s /world/pincher_world/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 --req 'name: "pieza_union" position {x: .. y: .. z: ..} orientation {w: 1}'` (lo lanza `escena_gz` con `subprocess`) |
| **Que el robot «agarre»** | Plugin `DetachableJoint`: publicar `Empty` en `/pincher/<pieza>/attach` suelda la pieza a `link4`; en `/detach` la suelta |
| **Saber dónde está un objeto** | `gz topic -e -t /world/pincher_world/dynamic_pose/info`; `poses.py` interpreta el texto |
| **Crear un objeto con física** | Un `<model>` con `<link>` que tenga `<inertial>`, `<collision>` y `<visual>` (lo genera `_cuerpo_pieza`) |
| **Objeto fijo** | `<static>true</static>` |
| **Mover una articulación** | Publicar `Float64` en `/pincher/gz/<articulación>` |

**Por qué `set_pose` y no solo física:** la etapa 1 es una caja negra; sus piezas «aparecen». El teletransporte representa a ese vecino. Lo que hace el Pincher (tomar, mover, soltar) sí lo hace la física y la trayectoria.

---

## 7. Proyecto: la estación 2 por dentro

### 7.1 Qué hace la estación

Recibe un **lote clasificado** (`/linea/e1/lote`) y una **orden** (`START E1`...). Por cada pieza de la receta: la toma de su cuna, la lleva a la **placa de entrega**, pide la zona al Epson (`SOLICITUD`), espera `LIBRE`, la suelta, avisa (`ENTREGADA`) y espera `RECIBIDA`, `COLOCADA`, `ZONA_LIBRE`. Al terminar, vuelve a HOME y publica `KIT_LISTO`.

### 7.2 Estados

`IDLE` (arrancó) → `HOME` → `READY` → `START` → `RUN` (moviéndose) ↔ `WAIT` (esperando al Epson) → `DONE`. Cualquier falla o `STOP` → `FAULT`; de ahí solo se sale con `RESET --seguro`. Después de `DONE` se puede lanzar otro `START` sin `RESET`.

### 7.3 Dónde está cada decisión

| Pregunta | Respuesta (archivo) |
|---|---|
| ¿Cómo sabe qué piezas lleva un kit? | `celda.py` `secuencia(receta, inventario)` + `recetas` en `estacion2.yaml` |
| ¿Cómo llega a una cuna sin chocar? | `secuencia.py` `_ir_q_alto`: sube, gira arriba, baja |
| ¿Cómo baja a la pieza? | `trayectoria.lineal`: recta en Z |
| ¿Cómo sabe que tiene la pieza? | `_sujeta`: dedos más abiertos que lo comandado (`umbral_pieza_rad`). En Gazebo se finge |
| ¿Cómo evita chocar con el Epson? | Variable `zona_propia`, `SOLICITUD`/`LIBRE`, y la pose de espera fuera de la zona |
| ¿Cómo se detiene? | `STOP`: `parar.set()`; entre tramos de 0.5 s se lanza `Falla("PARADA")` |
| ¿Qué pasa si el Epson no contesta? | A los 60 s: `TRANSFERENCIA_BLOQUEADA` → FAULT |
| ¿Cómo se registra? | CSV `~/pincher_p2_registro.csv` y `/linea/e2/registro` |
| ¿Dónde está la geometría de la celda? | `estacion2.yaml` (`puestos`) y `escena.yaml`; deben coincidir |
| ¿Qué verifica la celda al arrancar? | `Celda.validar`: inversa en cada agarre y aproximación, ancho de pinza, z mínima |

### 7.4 Por qué la celda tiene esa forma

El Pincher, con la pinza hacia abajo, solo alcanza unos **16 cm**. Por eso cunas y placas están sobre un **arco de 15 cm**. Las bandejas (a 50 cm) y el Epson (a 64 cm, dibujado a escala 1.5) están lejos porque los alimenta «la línea»: las piezas llegan por teletransporte y el Epson recoge de la placa. Sin giro de muñeca (4 DOF), la orientación de la pieza cambia solo por el rumbo entre puestos y la inclinación φ.

### 7.5 Las recetas y la entrega

`C0` = todo el lote (por tipo); `E1` = unión, tubo, tubo → `entrega_1`; `E2` = codo, tubo, tubo → `entrega_2`; `E3` = tee, tubo, tubo → `entrega_3`. Cada **tipo** de pieza tiene su propia placa (`puesto_entrega` en `piezas`): unión → `entrega_1`, codo → `entrega_2`, tee → `entrega_3`, tubo → `entrega_4`; por eso E1/E2/E3 usan dos placas (accesorio y tubos). `entrega_por_receta` queda como respaldo.

### 7.6 FIN contra STOP (la pregunta típica)

- **`FIN`:** termina el kit en curso con calma, deja el brazo en HOME y la estación en READY. No hay falla.
- **`STOP`:** corta entre tramos (≤ 0.5 s) y deja FAULT. Es **intencional**: tras un paro el operador confirma que la celda está segura. Se retoma con `orden RESET --seguro --home` (o el pulgar 3 s).
- Ninguno es paro de emergencia: la emergencia real es cortar la alimentación.

---

## 8. Gestos, visión y red

**Qué hace:** una cámara ve tu mano, MediaPipe devuelve 21 puntos, `dedos.py` cuenta los extendidos con distancias, `decision.py` exige mantener el gesto un tiempo y `nodo.py` publica la orden en `/linea/orden`.

**Qué modelo descargamos:** *MediaPipe Hand Landmarker* (`hand_landmarker.task`, float16, ~8 MB) de Google, con `wget` desde `storage.googleapis.com/mediapipe-models/...`; queda en `~/.cache/pincher_gestos/`.

**Cómo se implementó:** API *Tasks* de MediaPipe en modo `VIDEO` (sigue la mano entre fotogramas). Dos hilos: uno captura y detecta, otro (el temporizador de ROS) interpreta y publica.

**Por qué retención, enfriamiento y tolerancia:** para que un gesto accidental o un parpadeo del detector no mande una orden. `STOP` (palma abierta) se retiene solo 0.4 s y no espera el enfriamiento porque es la urgente.

**Gestos:** 5 dedos = STOP (0.4 s); 1 = HOME (1.2 s); 2 = START E1 (1.5 s); 3 = START E2 (1.5 s); 4 = FIN (1.2 s); índice + meñique = START E3 (1.5 s); solo pulgar = RESET + HOME (3 s); puño cerrado = START C0 en ciclo infinito (5 s).

**Celular como cámara:** app DroidCam o IP Webcam → URL `http://IP:4747/video` → `fuente:=<url>`. Misma red Wi-Fi y VM en adaptador puente. OpenCV lo abre como una cámara.

**Visor web:** `http://localhost:8090` (HTTP MJPEG). Cualquier navegador de la red lo ve.

**Cómo sirve para IoT y trabajo remoto seguro:** el operador manda órdenes y ve el estado desde un celular o navegador sin acercarse al brazo; los mensajes son JSON simples por red (ROS 2/DDS, TCP al Epson, HTTP al navegador). Para uso real: VPN o túnel SSH, no exponer puertos, `ip_epson` en el puente, SROS2/`ROS_DOMAIN_ID`. Y siempre: **el gesto no reemplaza el paro de emergencia físico**.

---

## 9. Recetario: cómo modificar cosas

Practica estos en el computador. Después de cada cambio: `python3 scripts/verificar_celda.py` y `pytest` si tocaste la estación; relanza Gazebo si tocaste el mundo.

**1. Mover una cuna.** Edita `radio`/`azimut` en `pincher_p2/config/estacion2.yaml` **y** en `pincher_gazebo/config/escena.yaml` (hay una prueba que las compara). Regenera el mundo: `cd ros2_ws/src/pincher_gazebo && python3 -m pincher_gazebo.mundo`. Verifica: `python3 scripts/verificar_celda.py` (que la inversa exista y las cunas sigan separadas ≥ 85 mm).

**2. Cambiar la velocidad del robot.** `pincher_p2/pincher_p2/trayectoria.py`: `V_MAX` (rad/s) para movimientos articulares y `v_lin` (m/s) en `lineal()`. En el robot real también `seguridad.velocidad_servo`.

**3. Agregar una receta (por ejemplo E4: unión, unión, tubo).** (a) `estacion2.yaml` → `recetas: E4: [union, union, tubo]` y `entrega_por_receta: E4: entrega_1` (solo respaldo: la placa real sale de `piezas.<tipo>.puesto_entrega`); (b) `celda.py`: `MODOS = {..., "E4": "E"}`; (c) `gestos.yaml` si quieres gesto; (d) `ros2 run pincher_p2 orden START E4`.

**4. Cambiar el gesto de una orden.** `pincher_gestos/config/gestos.yaml`. Ejemplo: que 3 dedos sea `START E3`: `3: {cmd: START, receta: E3, retencion_s: 1.5}`. Para un patrón exacto usa `por_patron` con cinco 0/1.

**5. Cambiar el color o tamaño de una pieza.** `escena.yaml` → `piezas.<tipo>.color`, `radio`, `alto`, `masa`. Regenera el mundo. (Si cambias `alto`, revisa `altura_agarre_m` en `estacion2.yaml`.)

**6. Más piezas de un tipo.** Agrega modelos a `piezas.<tipo>.modelos` en `escena.yaml`; agrega su `<xacro:soldadura modelo="..."/>` en `pincher_gz.urdf.xacro`; agrega el nombre a `piezas` y a `puentes_escena` en `gazebo.launch.py`; sube `inventario_inicial` y regenera el mundo.

**7. Cambiar la gravedad o la física.** `worlds/pincher_world.sdf`: dentro de `<world>` agrega `<gravity>0 0 -9.8</gravity>` o cambia `<max_step_size>`.

**8. Cambiar la mesa.** `pincher_world.sdf`, modelo `mesa`: `<pose>` y `<size>` en visual **y** collision.

**9. Cambiar la malla de un eslabón.** Reemplaza el STL en `pincher_description/meshes/` o el `mesh="..."` del link en el xacro.

**10. Cambiar las ganancias del brazo en Gazebo.** `pincher_gz.urdf.xacro`: `p_gain`, `d_gain` del `JointPositionController` de esa articulación. Si oscila, baja `p_gain` o sube `d_gain`.

**11. Cambiar un tópico o formato de mensaje.** Tópicos de la línea: `nodo.py` (`LineaROS.CANALES` y las suscripciones). Órdenes: `orden.py` (`construir`) y `nodo.py` (`_cb_orden`, `_trabajador`). Epson: `protocolo_tcp.py` y `InterfazP2.prg`.

**12. Cambiar la pose HOME o de espera.** `estacion2.yaml` → `poses_articulares`.

**13. Cambiar límites (Lab 5).** `pincher_lab5/config/limites.yaml`. **Límites del proyecto:** `cinematica.LIMITES`.

**14. Probar sin Gazebo.** `cd ros2_ws/src/pincher_p2 && python3 -m pytest -q test` y `python3 scripts/graficar_recorrido.py E1` (recorrido con robot ideal).

**15. Mandar el robot a una pose a mano.** `ros2 topic pub --once /pincher/command sensor_msgs/msg/JointState "{name: [waist, shoulder], position: [0.5, 0.3]}"`.

---

## 10. Preguntas tipo sustentación (con respuesta)

Responde primero en voz alta.

**Generales**

1. **¿Cómo cambia el código entre simulación y robot real?** No cambia. La interfaz es `/pincher/command` y `/joint_states`; cambia el launch: `modo:=gazebo` o `modo:=real`.
2. **¿Qué es un nodo, un tópico, un servicio?** Programa; canal de publicación/suscripción continuo; pregunta-respuesta puntual.
3. **¿Cómo se compila y se carga?** `colcon build --symlink-install` y `source install/setup.bash`.
4. **¿Por qué `--symlink-install`?** Los `.py`, `.yaml` y `.xacro` quedan enlazados: se edita sin recompilar.
5. **¿Por qué no pueden correr `lab5_ws` y `proyecto_ws` juntos?** Tienen paquetes con el mismo nombre y los mismos tópicos.

**Xacro y Gazebo**

6. **¿Qué es xacro?** XML con variables, expresiones y macros; se expande a URDF.
7. **¿Para qué la macro `visual_mesh_or_box`?** Elegir malla STL o caja según `use_meshes`.
8. **¿Qué agrega el xacro de Gazebo?** Inercias, amortiguamiento, controladores de posición, colisión en dedos y soldaduras.
9. **¿Por qué no hay `mimic` en Gazebo?** Gazebo lo maneja mal; el puente comanda `joint6` y `joint7`.
10. **¿Cómo se mueven los dedos?** `dedo = −0.0265 − 0.008·gripper`, limitado a [−0.04, −0.015] m.
11. **¿Qué es `ros_gz_bridge`?** Traduce mensajes ROS 2 ↔ Gazebo con reglas `tópico@tipo_ros[tipo_gz`.
12. **¿Cómo se agarra una pieza en la simulación?** `DetachableJoint` entre `link4` y el cuerpo de la pieza; `escena_gz` publica `attach` cuando la pinza cierra con el TCP sobre la pieza.
13. **¿Cómo se teletransporta?** `gz service .../set_pose` desde `escena_gz`.
14. **¿Por qué `initial_attach=false`?** Sin él, Gazebo suelda las piezas a la pinza al arrancar.
15. **¿Qué física tienen las piezas?** Masa 20 g (15 g los tubos), μ = 1.2, centro de masa bajo, colisión cilíndrica, amortiguamiento de velocidad.
16. **¿De dónde sale el mundo con las cunas?** De `escena.yaml` + `mundo.py` → `escena.sdf`.
17. **¿Qué hace el `SceneBroadcaster` con `dynamic_pose_hertz`?** Publica las poses de los cuerpos móviles a 10 Hz; `escena_gz` las lee.

**Cinemática**

18. **¿Por qué la inversa tiene dos soluciones?** Codo arriba y codo abajo; se elige la más cercana a la semilla y se penaliza el codo abajo.
19. **¿Cuándo no hay solución?** Cuando la distancia hombro–muñeca excede L2 + L3 o es menor que |L2 − L3|, o ninguna solución cabe en los límites o evita la autocolisión.
20. **¿Qué es φ?** La inclinación de la herramienta: 90° horizontal, 180° hacia abajo.
21. **¿Por qué el Pincher no puede girar la pieza?** Tiene 4 DOF y no tiene giro de muñeca.
22. **¿Cómo se evita barrer la mesa al girar?** `_ir_q_alto`: sube, endereza, gira arriba, baja.
23. **¿Por qué quíntica?** Velocidad y aceleración nulas en los extremos.

**Estación**

24. **¿Qué pasa si el Epson no responde?** A los 60 s: `TRANSFERENCIA_BLOQUEADA` → FAULT.
25. **¿Cómo evitan que los dos robots choquen?** `SOLICITUD`/`LIBRE`/`ENTREGADA`/`ZONA_LIBRE`, `zona_propia` y pose de espera fuera de la zona.
26. **¿Por qué `FAULT` y no volver solo a HOME?** Podría chocar a ciegas; el operador confirma la condición segura.
27. **¿Cómo se atiende `STOP` si el hilo está ocupado?** `STOP` no pasa por la cola; con `MultiThreadedExecutor` se atiende en otro hilo y la trayectoria se revisa entre tramos de 0.5 s.
28. **¿Cómo saben si hay pieza en la pinza?** Los dedos quedan más abiertos que lo comandado (real). En Gazebo se finge.
29. **¿Por qué reintento?** Un fallo de recogida aislado no debería parar el kit: un reintento y luego `PICK_FALLIDO`.
30. **¿Qué es el modo ciclo?** `START E1 --ciclo`: repite kits con cada lote hasta `FIN`, `STOP`, falla o `max_kits`.
31. **¿Cómo se repone el material en la simulación?** `KIT_LISTO` o `RESET` → a los 4 s lo del nido vuelve al almacén oculto; el siguiente lote lo reparte.

**Gestos y red**

32. **¿Qué modelo usan y cómo lo implementaron?** MediaPipe Hand Landmarker, API Tasks en modo VIDEO; 21 puntos; dedos por distancias.
33. **¿Por qué retención?** Evita falsos positivos; `STOP` retiene 0.4 s.
34. **¿Cómo conectan el celular?** App de cámara IP → URL MJPEG → `fuente:=url`; misma red y adaptador puente.
35. **¿Cómo se usaría en IoT o trabajo remoto?** Mensajes JSON por red; operador remoto con video del visor web; VPN y sin exponer puertos.
36. **¿Es seguro el gesto STOP?** Es una ayuda: **no** reemplaza el paro físico.

**Limitaciones y futuro**

37. **¿Qué limita el alcance?** Con pinza abajo ≈ 16 cm por el límite de la muñeca (±100°).
38. **¿Qué cambiaría en el robot real?** Detección real de pieza, calibración de puestos, velocidad de servo, sin `escena_gz`, Epson real por TCP.
39. **¿Qué mejoras propondrían?** Colisiones del brazo con la escena, MoveIt 2, HMI web, SROS2, detección de pieza por corriente del servo.

---

## 11. Lo que NO está verificado y cómo decirlo

Sé honesto: te lo van a preguntar y es mejor decirlo tú.

| Tema | Estado | Cómo decirlo |
|---|---|---|
| Pruebas automáticas (lógica) | Pasan: 72 + 46 + 49 (proyecto) y 28 (Lab 5) | «Probamos la lógica sin ROS; verificamos la integración en el laboratorio.» |
| Simulación completa en Gazebo del repositorio | Pendiente de confirmar en tu VM | «La escena se genera y se prueba su lógica; el comportamiento físico completo se valida en Gazebo.» |
| `dynamic_pose/info` | El formato de texto es una suposición razonable; `escena_gz` avisa a los 20 s si no llegan poses | Comando de diagnóstico: `gz topic -e -t /world/pincher_world/dynamic_pose/info -n 1` |
| Tubos de 45 mm parados | Estabilidad por confirmar | Tienen centro de masa bajo y `vigilar` los recoloca |
| MediaPipe con imágenes reales | Probado con manos sintéticas | «La lógica de dedos se probó con puntos sintéticos; con cámara se afina la luz y la distancia.» |
| Epson real y `InterfazP2.prg` | No probado en RC+ | «Es un ejemplo para acordar con quien programa el Epson.» |
| E1 con `FAULT` en el último elemento | Visto una vez, sin diagnosticar | Mirar la última línea `FALLA` del CSV |
| Alcance | Fabricante: 300 mm; nuestro modelo: 326 mm hasta el TCP | Son medidas distintas (centro de la base a la pinza vs. al TCP) |

---

## 12. Números y comandos para tener en la cabeza

**Robot:** d1 = 89.45 mm · L2 = 105.8 mm · L3 = 101 mm · L4 = 119 mm · β = 72.68° · TCP con q = 0 en (251.5, 0, 190.5) mm · alcance 326 mm (modelo), 300 mm (fabricante) · carga 50 g · 4 DOF + pinza.

**Límites:** Lab 5 ±120° cintura, ±100° resto, z mín. 15 mm, 1.0/0.8 rad/s · Proyecto: ±120°/±100°, z mín. 30 mm, `V_MAX` 0.7 rad/s.

**Celda:** cunas y placas a ≈ 15 cm, separación ≥ 86 mm, pinza abierta 1.20 rad (40 mm), apriete 0.15 rad · bandejas a 50 cm · Epson a 64 cm (escala 1.5) · mesa 1.1 × 1.6 m.

**Tiempos:** tramo 0.5 s · acuse del Epson 60 s · lote 60 s · retención de STOP 0.4 s, FIN 1.2 s, START 1.5 s, RESET 3 s, ciclo infinito 5 s · enfriamiento 2 s.

**Tests:** `pincher_p2` 72 · `pincher_gazebo` 46 · `pincher_gestos` 49 · `pincher_lab5` 28.

**Comandos de supervivencia:**

```bash
source /opt/ros/lyrical/setup.bash && source ~/proyecto_ws/install/setup.bash
ros2 launch pincher_gazebo bringup.launch.py modo:=gazebo escena:=true
ros2 launch pincher_p2 estacion2.launch.py
ros2 run pincher_p2 orden HOME
ros2 run pincher_p2 orden START E1 --ciclo
ros2 run pincher_p2 orden FIN
ros2 run pincher_p2 orden RESET --seguro --home
ros2 topic echo /linea/e2/estado
ros2 node list ; ros2 topic list ; rqt_graph
```
