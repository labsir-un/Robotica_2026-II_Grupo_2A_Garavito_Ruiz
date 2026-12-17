# Proyecto Final — Estación 2: orientación y entrega con Epson T3 y PhantomX Pincher X100

**Universidad Nacional de Colombia — Robótica 2026-II**

**Integrantes:** David Ruiz · Alexandra Garavito · Diego Fernández · Alejandro Zapata

**Profesores:** Pedro Fabián Cárdenas Herrera · Manuel Felipe Carranza Montenegro

**Entorno:** Ubuntu 26.04 LTS (máquina virtual en VirtualBox) · ROS 2 Lyrical Luth · Gazebo Jetty · Python 3 + `rclpy` · EPSON RC+ (SPEL+) en el lado del Epson

**Estación a cargo del grupo:** etapa 2 de la línea, con el **Epson T3-401S «Junior»** y el **PhantomX Pincher X100 No. 2 (P2)** en la estación 2.

📹 **Video explicativo del proyecto:** https://youtu.be/2gzamDJuYDU (inicia con la [introducción de LabSIR](https://drive.google.com/file/d/1wSxw7m7n5hXOtkc8C0H0lLAxTx3BqQSe/view?usp=sharing))

> Este documento es el **README principal y autocontenido** del proyecto: explica qué se hizo, con qué paquetes, cómo funciona cada nodo, cómo se simuló en Gazebo, cómo se usa, cómo se modifica y cómo se pasaría al robot real. Los recorridos línea por línea del código están en [`docs/CODIGO_LINEA_A_LINEA.md`](docs/CODIGO_LINEA_A_LINEA.md) y la guía de estudio del equipo en [`docs/GUIA_ESTUDIO.md`](docs/GUIA_ESTUDIO.md).

## Tabla de contenidos
1. [Descripción general](#1-descripción-general)
2. [Contexto: la línea y la estación 2](#2-contexto-la-línea-y-la-estación-2)
3. [Estructura del repositorio](#3-estructura-del-repositorio)
4. [Instalación: paquetes y descargas](#4-instalación-paquetes-y-descargas)
5. [El PhantomX Pincher X100 (P2)](#5-el-phantomx-pincher-x100-p2)
6. [Implementación](#6-implementación)
   - [6.1 Paquetes y nodos creados](#61-paquetes-y-nodos-creados)
   - [6.2 Descripción del robot: xacro paso a paso](#62-descripción-del-robot-xacro-paso-a-paso)
   - [6.3 Simulación en Gazebo paso a paso](#63-simulación-en-gazebo-paso-a-paso)
   - [6.4 La escena: objetos, física y teletransporte](#64-la-escena-objetos-física-y-teletransporte)
   - [6.5 Cinemática y trayectorias](#65-cinemática-y-trayectorias)
   - [6.6 Máquina de estados y secuencia de la estación](#66-máquina-de-estados-y-secuencia-de-la-estación)
   - [6.7 Protocolo con el Epson](#67-protocolo-con-el-epson)
   - [6.8 Visión artificial por gestos (MediaPipe)](#68-visión-artificial-por-gestos-mediapipe)
   - [6.9 Red: celular, navegador e IoT](#69-red-celular-navegador-e-iot)
   - [6.10 Comunicación con los motores: del tópico al servo](#610-comunicación-con-los-motores-del-tópico-al-servo)
7. [Arquitectura ROS 2](#7-arquitectura-ros-2)
8. [Diagramas de flujo](#8-diagramas-de-flujo)
9. [Uso](#9-uso)
10. [Dónde modificar cada cosa](#10-dónde-modificar-cada-cosa)
11. [Del simulador al robot real](#11-del-simulador-al-robot-real)
12. [Pruebas y resultados](#12-pruebas-y-resultados)
13. [Video](#13-video)
14. [Limitantes y mejoras](#14-limitantes-y-mejoras)
15. [Problemas frecuentes](#15-problemas-frecuentes)
16. [Conclusiones y referencias](#16-conclusiones-y-referencias)

---

## 1. Descripción general

El proyecto integra una **línea de manufactura flexible de cuatro estaciones** que arma kits de tubería. Nuestro grupo desarrolló la **estación 2**: recibe piezas ya clasificadas (uniones, codos, tees y tubos), las **toma con el PhantomX Pincher X100 (P2)**, las entrega en una **placa de transferencia** y avisa al **Epson T3-401S**, que las recoge, las coloca en su nido con la orientación correcta y devuelve el acuse. Cuando el kit está completo la estación publica `KIT_LISTO` y la línea sigue.

Lo que contiene el repositorio:

| Parte | Qué hace |
|---|---|
| **Lógica de la estación** (`pincher_p2`) | Máquina de estados IDLE · READY · RUN · WAIT · FAULT · DONE, recetas C0, E1, E2 y E3, cinemática propia del Pincher, trayectorias, protocolo de transferencia con el Epson, registro CSV y HMI de consola |
| **Simulación en Gazebo** (`pincher_gazebo`) | Robot con inercias y controladores de posición, mesa, cunas, bandejas, placas de entrega, Epson dibujado a escala, piezas con física real y un nodo (`escena_gz`) que sujeta, suelta y repone piezas |
| **Descripción y control** (`pincher_description`, `pincher_control`) | Modelo xacro con las mallas STL y controlador Dynamixel del robot real; vienen de la guía 06 de LabSIR, con dos cambios en `pincher_control` (offsets del cero y reintentos del bus, secciones 6.10 y 11) |
| **Órdenes por gestos** (`pincher_gestos`) | Cámara o celular → MediaPipe → cuenta de dedos → órdenes `HOME`, `START`, `FIN`, `STOP`, `RESET` |
| **Epson** (`epson/InterfazP2.prg`) | Ejemplo en SPEL+ de la interfaz TCP del lado del Epson |
| **Documentación y herramientas** | Planos, diagramas, CAD de cunas y nido, scripts que verifican la celda y grafican los recorridos |

La misma lógica corre en tres modos que comparten interfaz (`/pincher/command` y `/joint_states`): **RViz** (solo el modelo), **Gazebo** (física) y **robot real** (Dynamixel). Por eso la estación no cambia al pasar de simulación al robot.

---

## 2. Contexto: la línea y la estación 2

La línea tiene cuatro estaciones. Cada una publica y consume mensajes de la línea por tópicos con la misma convención.

| Etapa | Qué hace | En este repositorio |
|---|---|---|
| 1 | Separa y clasifica las piezas con visión (ABB) y las deja ya separadas por tipo | **Caja negra**: solo se simulan sus lotes (`/linea/e1/lote`) y la reposición de piezas |
| **2** | **Pincher P2 toma cada pieza y la entrega al Epson con orientación conocida** | **Nuestra** |
| 3 | Ensambla el kit | Consume `/linea/e2/kit` |
| 4 | Verifica y despacha | — |

### 2.1 Recetas

| Receta | Contenido del kit (orden de entrega) | Placas de entrega usadas |
|---|---|---|
| `C0` | Todo el inventario del lote, por tipo | las que correspondan a cada tipo |
| `E1` | unión, tubo, tubo | `entrega_1` (unión) y `entrega_4` (tubos) |
| `E2` | codo, tubo, tubo | `entrega_2` (codo) y `entrega_4` (tubos) |
| `E3` | tee, tubo, tubo | `entrega_3` (tee) y `entrega_4` (tubos) |

**Cuatro puntos de entrega, uno por tipo de pieza** (`puesto_entrega` de cada pieza en `estacion2.yaml`). Están a la derecha y detrás del Pincher, en un arco de radio 150 mm:

| Tipo | Placa | Radio (mm) | Azimut | x / y (mm) |
|---|---|---|---|---|
| unión | `entrega_1` | 150 | −20,0° | 141,0 / −51,3 |
| codo | `entrega_2` | 150 | −51,5° | 93,4 / −117,4 |
| tee | `entrega_3` | 150 | −83,0° | 18,3 / −148,9 |
| tubo | `entrega_4` | 150 | −114,5° | −62,2 / −136,5 |

El Epson ya recibe el `tipo` en cada trama (`SOLICITUD;id;tipo;...`), así que toma de la placa que corresponde a ese tipo. Límites que fijan la posición de la cuarta placa: la cintura llega a ±120° (`limites.yaml`) y con la pinza hacia abajo el brazo alcanza ≈150 mm; con separación ≥ 80 mm entre centros el arco ocupa de −20° a −114,5°. Para llevar las placas más atrás habría que ampliar el límite de cintura (el URDF permite ±150°).

El enunciado define cuatro tipos de pieza en la configuración C0 (codos, uniones, tees y tubos); la visión de la etapa 1 clasifica solo tres clases (codo, unión, tee) y los tubos acompañan cada receta. Por eso el repositorio conserva los cuatro tipos.

### 2.2 Estados de la estación

| Estado | Significado |
|---|---|
| `IDLE` | Arrancó o salió de una falla; sin lote y sin ir a HOME |
| `READY` | En HOME y lista para recibir `START` |
| `RUN` | Armando un kit (moviéndose) |
| `WAIT` | Esperando un acuse del Epson |
| `FAULT` | Falla o `STOP`; el brazo queda quieto con torque; exige `RESET` con condición segura |
| `DONE` | Kit terminado; el brazo está en HOME y se puede lanzar otro `START` |

### 2.3 La idea de diseño: el Pincher no gira la muñeca

Con 4 DOF se controlan x, y, z y la inclinación de la herramienta, pero **no su giro sobre su propio eje**. De ahí salen las reglas de la celda:

1. Toda pieza se presenta con su plano de simetría hacia el eje de la base, así que los dedos (que cierran tangencialmente) siempre ven el mismo ancho.
2. El cambio de orientación en planta es automático: Δrumbo = azimut de entrega − azimut de entrada.
3. El único giro adicional posible es la inclinación φ de la herramienta (180° pinza hacia abajo, 90° horizontal).
4. La **reorientación se hace por trayectoria** (qué puesto se toma y cuál se deja), no con trucos de la simulación: Gazebo solo aplica física.

---

## 3. Estructura del repositorio

```text
Proyecto_P2/
├── README.md                          resumen de la línea y enlaces
├── responsables.md                    reparto y bitácora
├── 01_arquitectura_global/ … 10_videos_evidencias/    una carpeta por entregable del enunciado
└── 03_estacion_orientacion_Epson_Pincher/             ← ESTACIÓN 2 (este README)
    ├── README.md
    ├── cad/                           cuna_V.stl, nido_vertical.stl, plantilla A3 1:1
    ├── docs/                          documentos, guía de estudio y fuentes .dot de los diagramas
    ├── epson/InterfazP2.prg           ejemplo SPEL+ de la interfaz con el Epson
    ├── img/                           planos, diagramas y recorridos (PNG)
    ├── pruebas/                       registros y mediciones de las pruebas
    ├── scripts/                       crear_workspace.sh, instalar_gestos.sh, verificar_celda.py,
    │                                  graficar_recorrido.py, plano_escena.py, generar_cad.py,
    │                                  preparar_puerto.sh
    └── ros2_ws/src/
        ├── pincher_control/           controlador Dynamixel (guía 06, con offsets del cero y reintentos)
        ├── pincher_description/       robot.xacro + 8 mallas STL + RViz (guía 06)
        ├── pincher_gazebo/            Gazebo: xacro con física, mundo, escena, puentes
        ├── pincher_p2/                lógica de la estación 2
        └── pincher_gestos/            órdenes por gestos con la cámara
```

Los paquetes están en `ros2_ws/src` y `scripts/crear_workspace.sh` los enlaza en `~/proyecto_ws/src`. Las carpetas `build/`, `install/` y `log/` no se suben.

---

## 4. Instalación: paquetes y descargas

### 4.1 Qué se necesita y para qué

| Qué | Cómo se instala | Para qué |
|---|---|---|
| ROS 2 Lyrical Luth | guía 02 de LabSIR | Middleware, `rclpy`, `launch`, `rviz2` |
| `colcon`, `rosdep` | `apt` | Compilar el workspace y resolver dependencias |
| `ros-lyrical-ros-gz` | `apt` | Gazebo Jetty (gz-sim 10), `ros_gz_sim` y `ros_gz_bridge` |
| `ros-lyrical-xacro`, `robot-state-publisher`, `joint-state-publisher`, `rviz2`, `tf2-tools` | `apt` | Modelo del robot, TF, visualización |
| `ros-lyrical-dynamixel-sdk` | `apt` | Hablar con los servos del robot real |
| `python3-numpy`, `python3-yaml`, `python3-matplotlib`, `python3-pytest`, `python3-tk`, `python3-serial` | `apt` | Cálculo, configuración, gráficas, pruebas, GUI y puerto serie |
| `mediapipe` | `pip` | Detector de manos (gestos). Trae `opencv` |
| `hand_landmarker.task` | `wget` (lo hace `instalar_gestos.sh`) | Modelo de 21 puntos de la mano de Google MediaPipe, ~8 MB, queda en `~/.cache/pincher_gestos/` |
| `ros-lyrical-rqt-image-view` | `apt` | Ver `/gestos/imagen` (opcional; también hay visor web) |
| Graphviz (`dot`) | `apt` (opcional) | Regenerar los diagramas de `docs/*.dot` |
| DroidCam o IP Webcam | tienda del celular | Usar el celular como cámara IP (opcional) |

### 4.2 Comandos

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep python3-tk python3-serial \
  python3-numpy python3-yaml python3-matplotlib python3-pytest graphviz \
  ros-lyrical-dynamixel-sdk ros-lyrical-xacro ros-lyrical-robot-state-publisher \
  ros-lyrical-joint-state-publisher ros-lyrical-rviz2 ros-lyrical-tf2-tools ros-lyrical-ros-gz
sudo usermod -aG dialout $USER        # solo para el robot real; cerrar sesión y volver a entrar
```

### 4.3 Workspace

```bash
cd ~ && unzip Proyecto_P2_Estacion2.zip          # crea ~/Proyecto_P2
~/Proyecto_P2/03_estacion_orientacion_Epson_Pincher/scripts/crear_workspace.sh   # crea ~/proyecto_ws y compila
```

El script (1) hace `source` de ROS 2, (2) crea `~/proyecto_ws/src` y **enlaza** (`ln -sfn`) cada paquete de `ros2_ws/src`, (3) inicializa `rosdep` si hace falta, (4) ejecuta `rosdep install` y (5) `colcon build --symlink-install`. Con el enlace simbólico, editar `.py`, `.yaml` o `.xacro` en el repositorio se refleja sin recompilar.

En cada terminal nueva:

```bash
source /opt/ros/lyrical/setup.bash && source ~/proyecto_ws/install/setup.bash
```

> **No usar a la vez** `lab5_ws` y `proyecto_ws`: los dos tienen `pincher_gazebo` y los mismos tópicos.

### 4.4 Gestos (una sola vez)

```bash
~/Proyecto_P2/03_estacion_orientacion_Epson_Pincher/scripts/instalar_gestos.sh
```

Instala `python3-pip`, `wget` y `rqt_image_view`, instala `mediapipe` con `pip --break-system-packages`, descarga el modelo `hand_landmarker.task` (comprueba que pese más de 1 MB) y abre un `HandLandmarker` de prueba para confirmar que carga.

---

## 5. El PhantomX Pincher X100 (P2)

El Pincher es un brazo de escritorio de cuatro grados de libertad más una pinza paralela, con servos Dynamixel en cada articulación. La versión PhantomX usa servos **AX-12A** (protocolo 1.0, valores 0–1023, centro 512); la versión Interbotix PincherX-100 usa **XL430** (protocolo 2.0, valores 0–4095, centro 2048). El controlador del repositorio soporta ambos con `motor_model:=ax12a|xl430`.

![Articulaciones del PhantomX Pincher X100 en la celda](img/pincher_articulaciones.jpg)

### 5.1 Características

| Característica | Valor | Fuente |
|---|---|---|
| Grados de libertad | 4 (cintura, hombro, codo, muñeca) + pinza | Fabricante |
| Giro de muñeca (roll) | **No tiene** | Fabricante |
| Alcance horizontal | 300 mm (centro de la base a la pinza); envergadura 600 mm | Fabricante (Trossen) |
| Alcance horizontal según nuestro modelo xacro | 326 mm (hasta el TCP) | Cálculo propio (laboratorio 5) |
| Carga útil de trabajo | 50 g, recomendado hasta ~50 % de extensión | Fabricante |
| Repetibilidad | ~5 mm | Fabricante |
| Masa | ~0.77 kg | Fabricante |
| Alimentación | 12 V, 2 A (USB a Dynamixel con U2D2 o USB2Dynamixel) | Fabricante |
| Interfaz | Puerto serie 1 Mbaud, IDs 1 a 5 | Controlador del repositorio |

### 5.2 Dimensiones usadas en el código

| Símbolo | Valor | Qué es |
|---|---|---|
| `D1` (= `d1`) | 0.08945 m | Altura del eje del hombro sobre la base |
| `L1` | 0.0445 m | Altura de la cintura al hombro en el xacro |
| `L2` | 0.1058 m | Brazo superior (√(0.0315² + 0.101²)) |
| `Lm` | 0.0315 m | Desplazamiento del codo respecto al eje del brazo |
| `L3` | 0.101 m | Antebrazo |
| `L4` | 0.119 m | Muñeca al TCP (`gripper_bar`) |
| `A_OFF` | 72.68° | Inclinación del brazo superior cuando q2 = 0 |

### 5.3 Límites que usa la estación

| Articulación | Rango | Dónde se define |
|---|---|---|
| `waist` | ±120° | `cinematica.LIMITES` (iguales a `pincher_lab5/config/limites.yaml`) |
| `shoulder`, `elbow`, `wrist` | ±100° | ídem |
| `gripper` | −π/2 … π/2 rad; mayor valor = más abierta | URDF |
| Dedos | −0.04 … −0.015 m con `dedo = −0.0265 − 0.008·gripper` | URDF y `mapeo.py` |

### 5.4 Alcance útil con la pinza hacia abajo

Las piezas se toman con la herramienta vertical (φ = 180°). Con el límite de muñeca de ±100° el TCP solo puede bajar y llegar así:

| Distancia al eje del hombro (r) | Altura máxima del TCP con la pinza abajo |
|---|---|
| 0.10 – 0.125 m | ≈ 0.09 m |
| 0.15 m | ≈ 0.08 m |
| 0.17 m | ≈ 0.06 m |
| 0.19 m | ≈ 0.04 m |

Por eso **todas las cunas y placas están a ≈ 15 cm de la base**, sobre un arco, y las bandejas y el Epson, que quedan fuera del alcance del P2, se alimentan «por la línea» (la etapa previa y el Epson las mueven). La celda se valida con `scripts/verificar_celda.py`: cada separación mínima entre cunas es de 86 mm (los dedos abiertos miden 40 mm).

![Planta de la celda](img/planta_celda.png)

![Alzado de poses](img/alzado_poses.png)

---
## 6. Implementación

### 6.1 Paquetes y nodos creados

Los cinco paquetes son `ament_python`. Cada uno se creó con la misma receta, que sirve para cualquier paquete nuevo:

1. **Carpeta del paquete** con el mismo nombre que el módulo de Python: `pincher_p2/pincher_p2/` (código) y `pincher_p2/` (raíz).
2. **`package.xml`**: nombre, versión, mantenedores, licencia, dependencias de ejecución (`rclpy`, `sensor_msgs`, `std_msgs`, `launch_ros`, `python3-yaml`) y `<build_type>ament_python</build_type>`. `rosdep` lee estas etiquetas para instalar dependencias.
3. **`setup.py`**: lista los paquetes de Python, los archivos de datos que se instalan en `share/<paquete>/` (`launch/*.launch.py`, `config/*.yaml`, `urdf/*.xacro`, `worlds/*.sdf`) y, sobre todo, los **`entry_points`** (`console_scripts`) que convierten una función `main` en un ejecutable de ROS 2.
4. **`setup.cfg`**: indica a `colcon` que los ejecutables van a `lib/<paquete>` (de ahí los encuentra `ros2 run`).
5. **`resource/<paquete>`**: archivo vacío que registra el paquete en el índice de ament.
6. **`test/`** con `pytest` (`conftest.py` agrega la raíz del paquete al `sys.path`).

Ejemplo, `pincher_p2/setup.py`:

```python
entry_points={"console_scripts": [
    "estacion = pincher_p2.nodo:main",             # ros2 run pincher_p2 estacion
    "simulador_linea = pincher_p2.simulador_linea:main",
    "orden = pincher_p2.orden:main",
    "puente_epson = pincher_p2.puente_epson:main",
]}
```

Tabla de ejecutables (`ros2 run <paquete> <ejecutable>`) y de nodos que crean:

| Paquete | Ejecutable | Nombre del nodo | Archivo | Qué hace |
|---|---|---|---|---|
| `pincher_p2` | `estacion` | `estacion2_p2` | `nodo.py` | Recibe órdenes, lotes y acuses del Epson; ejecuta la secuencia; publica estado, alarmas, kit y registro; comanda al robot |
| `pincher_p2` | `simulador_linea` | `simulador_linea` | `simulador_linea.py` | Imita a la etapa 1 (un lote cada 3 s) y al Epson (LIBRE, RECIBIDA, ZONA_LIBRE, COLOCADA) |
| `pincher_p2` | `orden` | `orden_hmi` | `orden.py` | HMI de consola: publica una orden o un lote y termina |
| `pincher_p2` | `puente_epson` | `puente_epson` | `puente_epson.py` | Servidor TCP (puerto 2001) entre los tópicos y el controlador Epson |
| `pincher_gazebo` | `gz_command_bridge` | `pincher_gz_bridge` | `gz_command_bridge.py` | `/pincher/command` → `/pincher/gz/*`; servicios de HOME, parada y torque |
| `pincher_gazebo` | `escena_gz` | `escena_gz` | `escena_gz.py` | Agarre, soltado, reposición y vigilancia de piezas en Gazebo |
| `pincher_gestos` | `gestos` | `gestos` | `nodo.py` | Cámara → dedos → órdenes en `/linea/orden`; imagen anotada |
| `pincher_gestos` | `probar_imagen` | — | `probar_imagen.py` | Cuenta los dedos de una foto (prueba sin ROS) |
| `pincher_control` | `control_servo` | `pincher_controller` | `control_servo.py` | Controlador Dynamixel (robot real o sin hardware) |
| `pincher_control` | `pincher_gui`, `scan_dynamixel` | `pincher_gui`, `dynamixel_scanner` | — | GUI de sliders; escáner de IDs |

Los **launch** (`ros2 launch <paquete> <archivo>`):

| Launch | Qué arranca |
|---|---|
| `pincher_gazebo bringup.launch.py` | Un solo comando para `modo:=gazebo`, `rviz` o `real` |
| `pincher_gazebo gazebo.launch.py` | Gazebo, `robot_state_publisher`, creación del robot, `ros_gz_bridge`, `gz_command_bridge`, `escena_gz` y RViz |
| `pincher_p2 estacion2.launch.py` | `estacion`, `simulador_linea` (opcional) y `puente_epson` (opcional) |
| `pincher_gestos gestos.launch.py` | `gestos` con reinicio automático si el proceso muere (`respawn=True`) |
| `pincher_control pincher_system.launch.py` | Controlador, `robot_state_publisher`, RViz y GUI |
| `pincher_description display.launch.py` | Solo el modelo en RViz |

### 6.2 Descripción del robot: xacro paso a paso

El robot está en `pincher_description/urdf/robot.xacro` (el de la guía 06) y se extiende en `pincher_gazebo/urdf/pincher_gz.urdf.xacro` para Gazebo. **Xacro** es XML con variables, expresiones (`${...}`), macros y condicionales; `xacro archivo.xacro` lo expande a un URDF normal.

**Paso 1 — Argumentos y propiedades.**

```xml
<xacro:arg name="use_meshes" default="true"/>   <!-- argumento de línea de comandos -->
<xacro:property name="L1" value="0.0445"/>      <!-- constantes reutilizables -->
<xacro:property name="L2" value="0.1010"/>  <xacro:property name="L3" value="0.1010"/>
<xacro:property name="L4" value="0.1190"/>  <xacro:property name="Lm" value="0.0315"/>
```

Se usan después como `${L2}` y dentro de expresiones: `${0.08945-L1}`, `${-atan2(L2,Lm)}`, `${pi/2}`.

**Paso 2 — Material.** `pincher_black` (gris casi negro) para todo el robot.

**Paso 3 — Macro `visual_mesh_or_box`.** Recibe una malla y una caja alternativa. Con `use_meshes:=true` pone un `<visual>` con la malla STL (`scale="0.001 0.001 0.001"` porque las mallas están en milímetros); con `false`, una caja del tamaño del eslabón. Sirve para ver el modelo aunque falten las mallas.

**Paso 4 — La cadena cinemática.** El árbol es una cadena de `<link>` (cuerpos) y `<joint>` (uniones):

```text
world ─(fixed)→ link0 ─waist→ link1 ─shoulder→ link2 ─elbow→ link3 ─wrist→ link4
                                                                          ├─(fixed joint4)→ gripper_bar ← TCP
                                                                          └─gripper→ prop
gripper_bar ─joint6→ finger_1        gripper_bar ─joint7→ finger_2
```

| Joint | Tipo | Eje | Origen respecto al padre | Límite |
|---|---|---|---|---|
| `joint_world` | fixed | — | `world` → `link0` | — |
| `waist` | revolute | z | `z = 0.08945 − L1` | ±150°, 2 rad/s |
| `shoulder` | revolute | z (con `rpy = −π/2 0 0`) | `z = L1` | ±150° |
| `elbow` | revolute | z | `(Lm, −L2, 0)`, giro `−atan2(L2, Lm)` | ±150° |
| `wrist` | revolute | z | `L3` rotado `atan2(L2, Lm)` | ±150° |
| `joint4` | fixed | — | `(L4, 0, 0)`, `rpy = (−π/2, 0, −π/2)` | — |
| `gripper` | revolute | z | `(0.066, 0, 0)` | ±π/2 |
| `joint6`, `joint7` | prismatic | y | `z = 0.08605 − L4` | −0.04 … −0.015 m |

Cada `<joint>` tiene `<origin xyz rpy>` (pose del hijo respecto al padre), `<axis>` (eje de giro o deslizamiento) y `<limit lower upper effort velocity>`. **Los límites ±150° del xacro son los del modelo**; la estación usa ±120° y ±100° (más estrechos) por seguridad.

**Paso 5 — Pinza con `<mimic>`.** En `robot.xacro`, `joint6` copia a `gripper` con `multiplier=-0.008` y `offset=-0.0265`, y `joint7` copia a `joint6`. Así un solo valor de `gripper` mueve los dos dedos en RViz.

**Paso 6 — Qué agrega el xacro de Gazebo** (`pincher_gz.urdf.xacro`, `escena:=true`):

| Agregado | Detalle |
|---|---|
| `<inertial>` por link | Masa: base 0.3 kg, link1 0.04, link2 0.05…; sin inercia Gazebo no simula |
| `<dynamics damping>` | 0.1 en cintura, hombro, codo y muñeca; 0.02 en los dedos |
| Sin `<mimic>` | Los dedos los comanda el puente: `joint6 = joint7 = −0.0265 − 0.008·gripper` |
| `colision_dedo` (macro) | Con `escena:=true`, una caja de colisión de 55 × 16 × 29 mm en cada dedo (extremos de la malla STL) y fricción `mu = 1.0` |
| `soldadura` (macro) | Un plugin `DetachableJoint` por pieza: `parent_link=link4`, `child_model=<pieza>`, `child_link=cuerpo`, tópicos `/pincher/<pieza>/attach` y `/detach`, y `initial_attach=false` |
| `JointStatePublisher` | Publica el estado de las articulaciones |
| `JointPositionController` ×7 | Un PID de posición por articulación (cintura P=8 D=0.3; hombro P=30 D=0.8; codo P=12 D=0.3; muñeca P=5 D=0.05; pinza P=0.1 D=0.005; dedos P=300 D=2) escuchando `/pincher/gz/<articulación>` |

Los 10 `soldadura` corresponden a las 10 piezas: `pieza_union`, `pieza_union2`, `pieza_codo`, `pieza_codo2`, `pieza_tee`, `pieza_tee2` y `pieza_tubo1…4`.

> `initial_attach=false` es clave: sin esa línea, Gazebo 9 en adelante suelda las piezas a la pinza al arrancar y viajan con el brazo. Una prueba de `pincher_gazebo` lo verifica y, además, `escena_gz` publica `detach` de toda pieza no sujeta cada 2 s.

### 6.3 Simulación en Gazebo paso a paso

`gazebo.launch.py` construye todo en este orden:

1. **Rutas de recursos.** Fija `GZ_SIM_RESOURCE_PATH` con la carpeta padre de `pincher_description` y de `pincher_gazebo`. Así Gazebo resuelve `package://pincher_description/meshes/px100_*.stl`.
2. **Mundo.** Elige `escena.sdf` si `escena:=true`, `pincher_world.sdf` si no, o el archivo de `world:=`. Lanza `gz sim -r <mundo>` (`-s` sin ventana si `gui:=false`; `-r` arranca la simulación ya corriendo). `gz_extra:="--render-engine ogre"` se agrega para máquinas virtuales.
3. **`xacro` → `robot_description`.** `Command([xacro, pincher_gz.urdf.xacro, use_meshes:=..., escena:=...])` y `robot_state_publisher` (con `use_sim_time: True`) lo publica y emite el TF a partir de `/joint_states`.
4. **Aparición del robot.** `ros_gz_sim create -topic robot_description -name pincher -x 0 -y 0 -z 0` toma ese URDF y crea el modelo `pincher` en el mundo.
5. **Puente de ros_gz.** `parameter_bridge` con una lista de reglas `tópico@tipo_ROS[tipo_gz` (la dirección la marca el símbolo: `[` Gazebo → ROS, `]` ROS → Gazebo):
   - `/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock`
   - `/world/pincher_world/model/pincher/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model` → renombrado a `/joint_states`
   - `/pincher/gz/<articulación>@std_msgs/msg/Float64]gz.msgs.Double` ×7
6. **Puente de la escena** (`escena:=true`): otro `parameter_bridge` con `/pincher/<pieza>/attach` y `/detach` como `std_msgs/msg/Empty]gz.msgs.Empty` para las 10 piezas.
7. **Nodos propios.** `gz_command_bridge` y, con escena, `escena_gz`, ambos con `use_sim_time`.
8. **RViz.** `rviz2 -d pincher.rviz`.

`bringup.launch.py` incluye `gazebo.launch.py` (modo `gazebo`) o `pincher_system.launch.py` (modos `rviz` y `real`) con una función `OpaqueFunction`, y por eso los mismos comandos sirven para todo.

**El mundo base** (`pincher_world.sdf`):

| Elemento | Valor | Para qué |
|---|---|---|
| Física | `type="dart"`, `max_step_size = 0.001` s, `real_time_factor = 1.0` | Motor DART con paso de 1 ms, tiempo real |
| Plugins | `Physics`, `UserCommands`, `SceneBroadcaster` (`dynamic_pose_hertz = 10`) | Simula; permite `set_pose`; publica las poses de los cuerpos móviles a 10 Hz (de ahí lee `escena_gz`) |
| Luz | direccional con sombras | Visibilidad |
| `mesa` | caja estática de 1.1 × 1.6 × 0.02 m centrada en (0.15, −0.05, −0.01) | Cara superior en **z = 0**, donde apoya la base del robot |

**Gravedad.** No se declara: el valor por defecto del mundo SDF es `0 0 −9.8 m/s²`. Los cuerpos con `<static>true</static>` (mesa, cunas, placas, bandejas, Epson) no se mueven; los demás caen y chocan.

### 6.4 La escena: objetos, física y teletransporte

La escena es el archivo `worlds/escena.sdf`, **generado** (no escrito a mano) por `pincher_gazebo/mundo.py` a partir de `config/escena.yaml`:

```bash
cd ~/Proyecto_P2/03_estacion_orientacion_Epson_Pincher/ros2_ws/src/pincher_gazebo
python3 -m pincher_gazebo.mundo        # escribe worlds/escena.sdf
```

`mundo.generar()` toma `pincher_world.sdf` y le inserta antes de `</world>` los modelos que produce `escena_sdf(cfg)`.

#### Qué crea `escena_sdf`

| Objeto | Cómo se genera | Propiedades |
|---|---|---|
| `cuna_entrada_<tipo>` (×4) | `_caja` en `soportes` | Estática, 50 mm, girada hacia el eje del Pincher, colisión |
| `placa_entrega_1/2/3/4` | `_caja` | Estática, 60 mm, girada según su azimut |
| `bandeja_<tipo>` (×4) | `_bandeja`: fondo y cuatro paredes bajas | Estática; fila recta a `y = 0.5`, `x = 0.27, 0.11, −0.05, −0.21` |
| `almacen_oculto` | Link solo con colisión | Piso invisible a `z = −0.6`: aquí vuelven las piezas |
| `nido_epson` | `_caja` 360 × 160 × 18 mm | Placa donde el Epson deja las piezas (10 ranuras) |
| `epson_t3` | `_epson_t3(cfg)`: base, columna y dos eslabones con 2-link IK hacia el nido | Estático, a escala 1.5 (el T3-401S real tiene alcance de 400 mm) |
| 10 piezas | `_cuerpo_pieza` | Cuerpo rígido con física real |

#### Física de las piezas

```xml
<link name="cuerpo">
  <velocity_decay><linear>0.05</linear><angular>0.3</angular></velocity_decay>
  <inertial>
    <pose>0 0 -0.35·h 0 0 0</pose>      <!-- centro de masa bajo: lastre en la base -->
    <mass>0.02</mass>                   <!-- 0.015 kg los tubos -->
    <inertia> ixx = iyy = m(3r²+h²)/12,  izz = m r²/2 </inertia>
  </inertial>
  <collision><geometry><cylinder r=0.0135 length=0.045/></geometry>
    <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>
  <visual> ... forma visual según el tipo ... </visual>
</link>
```

- Colisión **cilíndrica vertical** (no depende de la orientación de los dedos) y fricción alta (μ = 1.2) para que no resbalen en la pinza.
- Centro de masa a −0.35·h: pieza «pesada abajo», estable ante roces.
- `velocity_decay` amortigua lo que las empuje.
- La forma de **codo y tee** solo es visual (apéndices que no colisionan); unión y tubo son cilindros.
- Colores: unión azul claro, codo naranja, tee verde, tubo gris claro; el tubo mide Ø 21.3 mm × 45 mm.

#### Cómo agarra el Pincher: `escena_gz` y `escena.py`

La lógica pura está en `escena.py` (clase `Escena`, sin ROS ni Gazebo, por eso es probable con pytest) y `escena_gz.py` la conecta con ROS y Gazebo. Una pieza está siempre en un **lugar**: `reposicion`, `bandeja`, `cuna`, `sujeta`, `transferencia`, `nido` o `suelta`.

| Evento | Quién lo detecta | Qué hace la escena |
|---|---|---|
| Llega un lote `CLASIFICADO` | `/linea/e1/lote` | `nuevo_lote`: reparte las piezas del inventario en las bandejas (cayendo desde 15 mm, una cada 0.9 s) y pone la primera en la cuna |
| Cuna vacía y el TCP se aleja > 80 mm | temporizador 0.25 s | `rellenar`: la siguiente de la bandeja pasa a la cuna |
| `/pincher/command` con `gripper < 0.30` durante 0.5 s | suscripción | `cerrar`: busca la pieza más cercana al TCP (≤ 30 mm en XY, TCP ≤ 70 mm sobre la cuna y no tumbada), la **centra** entre los dedos con `set_pose` y publica `attach` |
| `gripper ≥ 0.30` | suscripción | `abrir`: publica `detach`; si el TCP está sobre una placa, la pieza queda en `transferencia`; si no, `suelta` y **cae por su peso** |
| Epson contesta `RECIBIDA` | `/linea/e2/epson/respuesta` | `recibida`: levanta la pieza 9 cm y la deja en una ranura de su nido |
| `KIT_LISTO` o `RESET` | `/linea/e2/kit`, `/linea/e2/estado` | `retirar_entregadas`: tras 4 s, lo del nido y lo suelto vuelve al almacén oculto |
| Cada segundo | temporizador 1 s | `vigilar`: si una pieza se movió > 25 mm de su sitio, se inclinó > 35° o cayó, y el brazo no está a menos de 60 mm, a los 2.5 s la **recoloca** |

#### Funciones de Gazebo que se usan

| Función | Cómo se invoca | Para qué |
|---|---|---|
| **Teletransportar un modelo** (`set_pose`) | `gz service -s /world/pincher_world/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 --req 'name: "pieza_union" position {x: .. y: .. z: ..} orientation {w: 1}'` (lo lanza `escena_gz` con `subprocess`) | Reponer, recolocar y centrar piezas; la orientación se pone vertical y la velocidad la absorbe la física |
| **Soldar / soltar** (`DetachableJoint`) | Publicar un `Empty` en `/pincher/<pieza>/attach` o `/detach` | Crea o rompe una unión fija pinza–pieza: la pieza viaja con el brazo |
| **Leer poses reales** | `gz topic -e -t /world/pincher_world/dynamic_pose/info` (hilo `LectorPoses`; `poses.py` interpreta el texto protobuf) | Saber dónde está cada pieza para agarrar y vigilar |
| **Controlar articulaciones** | `JointPositionController` + `/pincher/gz/<j>` | Mover el brazo |

> **Por qué `set_pose` y no solo física.** La etapa previa es una caja negra: las piezas «llegan» y «se van» sin que el Pincher las toque. El teletransporte representa a ese vecino; todo lo que hace el Pincher (tomar, mover, soltar) sí lo hace la física y la trayectoria.

### 6.5 Cinemática y trayectorias

Toda la estación usa un único modelo cinemático (`pincher_p2/cinematica.py`, sin ROS). Gazebo y el robot real reciben los mismos ángulos de articulación: la diferencia está solo en cómo cada uno los ejecuta (secciones 6.3 y 6.10). Esta sección explica el modelo, las dos cinemáticas y qué se hace con sus resultados hasta que las articulaciones se mueven.

#### 6.5.1 Modelo y convenciones

| Símbolo | Significado |
|---|---|
| `q1` (`waist`) | Giro de la cintura; gira todo el plano del brazo alrededor del eje vertical |
| `q2`, `q3`, `q4` | Hombro, codo y muñeca; los tres ejes son paralelos y el brazo se mueve en un plano vertical. Positivo = el brazo baja |
| `φ` | Inclinación de la herramienta: 90° horizontal, 180° pinza hacia abajo, 0° hacia arriba. `φ = 90° + q2 + q3 + q4` |
| `D1`, `L2`, `L3`, `L4` | 0,08945 m (altura del hombro), 0,1058 m (brazo superior), 0,1010 m (antebrazo), 0,1190 m (muñeca al TCP) |
| `A_OFF` | 72,68°: inclinación del brazo superior con `q2 = 0` (el codo está desplazado 31,5 mm del eje del brazo) |

El modelo equivale a la tabla DH del laboratorio 5, con filas (θ desfase, d, a, α) = (0, D1, 0, −90°), (−A_OFF, 0, L2, 0), (A_OFF, 0, L3, 0), (0, 0, L4, 0). Las dos formulaciones se compararon con 2000 poses aleatorias y coinciden hasta 1e-16. Con `q = 0` el TCP queda en (0,2515; 0; 0,19045) m con `φ = 90°`: la «L» que es el `HOME` de la estación.

Límites: cintura ±120°, hombro, codo y muñeca ±100° (el URDF permite ±150°).

#### 6.5.2 Cinemática directa: de ángulos a posición

Se resuelve en el plano vertical del brazo, sumando tres «flechas» (cada eslabón), y después se gira ese plano un ángulo `q1`:

```text
th2 = A_OFF − q2                  inclinación del brazo superior
th3 = −(q2 + q3)                  inclinación del antebrazo
cab = q2 + q3 + q4                inclinación de la herramienta (hacia abajo)

codo    = ( L2·cos th2 ,  D1 + L2·sin th2 )
muñeca  = codo + L3 · ( cos th3 ,  sin th3 )
TCP     = muñeca + L4 · ( cos cab , −sin cab )          →  (r, z)

x = r·cos q1      y = r·sin q1      z = z      φ = 90° + cab
```

La directa no mueve nada: se usa para **comprobar y proteger**:

- Dar los puntos codo, muñeca y TCP en 3D (`puntos(q)`), que alimentan la verificación de **altura mínima** (ningún punto por debajo de `z_minima`) y de **autocolisión**.
- Fijar el punto de partida de las rectas (`lineal`) a partir de la configuración actual medida en `/joint_states`.
- Validar la inversa: en las pruebas se aplica la inversa a una pose y la directa al resultado, y debe volver a la pose.

#### 6.5.3 Cinemática inversa: de posición a ángulos

Se pide una pose `(x, y, z, φ)`: cuatro datos para cuatro incógnitas, por lo que existe solución cerrada. El método es **geométrico, con desacople de muñeca y ley de cosenos**:

```text
1. Cintura           q1 = atan2(y, x)                      deja el problema en el plano (r, z), r = √(x²+y²)
2. Desacople         cab = φ − 90°
                     r_w = r − L4·cos(cab)                 posición de la muñeca, sin conocer q2 ni q3
                     z_w = z + L4·sin(cab)
3. Triángulo         d = √( r_w² + (z_w − D1)² )           lados: L2, L3 y d
   ¿Alcanzable?      |L2 − L3| ≤ d ≤ L2 + L3               0,005 m ≤ d ≤ 0,207 m
4. Ley de cosenos    cos δ = (L2² + d² − L3²) / (2·L2·d)
                     γ = atan2(z_w − D1, r_w)
                     th2 = γ ± δ                           dos soluciones: codo arriba y codo abajo
5. Antebrazo         codo = (L2·cos th2, D1 + L2·sin th2)
                     th3 = atan2(z_w − codo_z, r_w − codo_r)
6. Ángulos de motor  q2 = A_OFF − th2
                     q3 = −th3 − q2
                     q4 = cab − q2 − q3                    completa la inclinación de la herramienta
```

Después de calcular las soluciones, `inversa(pose, semilla)`:

1. descarta las que salen de los límites articulares o chocan con el propio robot (herramienta a menos de 30 mm del brazo superior; antebrazo o herramienta a menos de 45 mm de la columna de la base);
2. entre las que quedan, elige la **más cercana a la configuración actual** (`semilla`), para que el movimiento sea corto, y penaliza el codo abajo;
3. si no queda ninguna, lanza `SinSolucion`, que la estación convierte en la falla `PERDIDA_REFERENCIA` (el brazo no se mueve).

Los puestos del YAML están en coordenadas cilíndricas y `pose_polar` las convierte: `x = radio·cos(azimut)`, `y = radio·sin(azimut)`, `z = z_apoyo + altura_agarre (+ altura_aprox)` y `φ = 180°`.

**Ejemplo** (agarre de la unión, TCP en (0,1475; 0,0368; 0,040) m con la pinza hacia abajo):

| Punto | `q1` | `q2` | `q3` | `q4` |
|---|---|---|---|---|
| Aproximación (z = 0,070 m) | 14,0° | 11,7° | −15,6° | 94,0° |
| Agarre (z = 0,040 m) | 14,0° | 13,0° | −0,5° | 77,5° |

Al evaluar la directa con esos ángulos se obtiene de nuevo (0,1475; 0,0368; 0,040) m y `φ = 180°`.

#### 6.5.4 Qué pasa después de calcular: de la pose a los motores

La inversa no mueve el robot: solo entrega la configuración destino. Lo que sigue es siempre el mismo flujo, en `secuencia.py`, `trayectoria.py` y `nodo.py`:

```mermaid
flowchart TD
  A["Puesto del YAML<br/>radio, azimut, z, φ"] --> B["pose_polar → Pose x,y,z,φ"]
  B --> C["inversa(pose, q actual)<br/>q destino"]
  C --> D{"Tipo de movimiento"}
  D -->|"entre puestos, giro, HOME"| E["articular: quíntica en el espacio de articulaciones"]
  D -->|"bajar y subir en recta"| F["lineal: recta del TCP,<br/>inversa punto a punto"]
  E --> G["Verificaciones previas:<br/>altura mínima, autocolisión, límites"]
  F --> G
  G --> H["Trocear en tramos de 0,5 s"]
  H --> I{"¿STOP?"}
  I -->|sí| X["Falla PARADA: el brazo queda quieto"]
  I -->|no| J["Publicar /pincher/command a 50 Hz<br/>(las 4 articulaciones en cada mensaje)"]
  J --> K["Comparar con /joint_states<br/>(tolerancia 0,06 rad, hasta 4 s)"]
  K -->|llegó| H
  K -->|no llegó| Y["Falla PERDIDA_REFERENCIA"]
```

**Trayectoria articular (`articular`).** Entre la configuración actual `q0` y la destino `qf` se genera un perfil de quinto orden:

```text
q(t) = q0 + s(τ)·(qf − q0),     τ = t / T,     s(τ) = 10τ³ − 15τ⁴ + 6τ⁵
T = max( 0,4 s ,  1,875·Δ_máx / V_MAX ),     V_MAX = 0,7 rad/s,   Δ_máx = mayor recorrido entre las cuatro articulaciones
```

`s` arranca y termina con velocidad y aceleración nulas, así que el brazo acelera y frena suavemente (la velocidad pico es 1,875·Δ/T). Se calcula un punto cada 0,1 s.

**Trayectoria lineal (`lineal`).** Para bajar a agarrar y subir con la pieza, el TCP debe seguir una recta vertical. Se interpolan `x, y, z` y `φ` con la misma curva `s(τ)` (velocidad lineal de 0,04 m/s) y **en cada punto se resuelve la inversa** tomando como semilla la configuración anterior. Si entre dos puntos alguna articulación salta más de 0,35 rad, se rechaza por cambio de configuración.

**¿Se mueven las articulaciones una a una o todas a la vez?** Todas a la vez dentro de cada movimiento: cada mensaje de `/pincher/command` lleva las metas de las cuatro articulaciones y todas siguen la misma curva `s(τ)`, así que arrancan, aceleran, frenan y llegan al mismo tiempo (la que más recorre fija la duración). Lo que sí es **secuencial son los movimientos**, para no barrer la mesa:

| Movimiento | Cómo se calcula | Qué articulaciones se mueven |
|---|---|---|
| Ir sobre un puesto con cambio de cintura (`_ir_q_alto`) | Tres tramos `articular`: (1) subir y enderezar el brazo hasta `q = [cintura, 0, 0, 0]`; (2) girar la cintura con el brazo recto y alto; (3) bajar al plano del destino | (1) hombro, codo y muñeca; (2) solo la cintura; (3) hombro, codo y muñeca |
| Ir sobre un puesto sin giro de cintura | Un tramo `articular` a la pose de aproximación | Las cuatro |
| Descender al agarre, subir con la pieza, bajar a la placa | `lineal` (recta vertical) | Las cuatro, coordinadas por la inversa punto a punto |
| `HOME` | `articular` a `q = 0` | Las cuatro |
| Pinza | Comando aparte en `gripper`; se esperan 0,8 s | Solo la pinza |

**Después de la trayectoria** (`_ejecutar` en `secuencia.py` y `mover` en `nodo.py`):

1. Se comprueba que ningún punto del brazo baje de `z_minima` y que no haya autocolisión en toda la trayectoria. Si falla, no se mueve nada.
2. La trayectoria se parte en tramos de 0,5 s (`trocear`). Antes de cada tramo se revisa si hay `STOP`; por eso la parada de software tarda como máximo 0,5 s.
3. Cada tramo se publica a 50 Hz en `/pincher/command` interpolando linealmente entre los puntos de 0,1 s.
4. Al terminar el tramo se lee `/joint_states` y se compara con el objetivo. Se acepta con error ≤ 0,06 rad (0,15 rad si el brazo ya está quieto, por la caída que produce la gravedad). Si no llega, se reenvía el objetivo cada 50 ms hasta 4 s; si no llega, falla con `PERDIDA_REFERENCIA`.
5. Gazebo y el robot real ejecutan los mismos mensajes: en Gazebo, `pincher_gz_bridge` los pasa a los controladores de posición de cada articulación (que actúan al mismo tiempo); en el robot real, `pincher_controller` convierte cada ángulo a unidades del servo y se lo escribe a cada Dynamixel (sección 6.10).

![Recorrido E1](img/recorrido_E1.png)

Tiempos de movimiento con robot ideal (sin esperas del Epson ni asentamiento real): E1 106 s, E2 119 s, E3 131 s.

---
### 6.6 Máquina de estados y secuencia de la estación

`pincher_p2/secuencia.py` contiene la clase `Estacion`, **sin ROS**: recibe un objeto `robot` (`mover`, `pinza`, `posicion_pinza`, `q_actual`) y un objeto `linea` (`publicar`, `esperar`, `vaciar`, `reloj`). En las pruebas son un robot ideal y una línea virtual; en el nodo, `RobotROS` y `LineaROS`.

| Método | Qué hace |
|---|---|
| `home()` | De IDLE/READY/DONE a q = 0 pasando por RUN (así `STOP` se atiende); termina en READY. Rechaza si hay FAULT, la zona es de P2 o hay RUN/WAIT |
| `start(receta)` | Un kit completo: valida receta y material con `Celda.secuencia`; por cada pieza `_tomar` y `_transferir`; HOME; publica `KIT_LISTO`; termina en DONE |
| `ciclo(receta, max_kits)` | Repite `start` con cada lote nuevo hasta `FIN`, `STOP`, falla o `max_kits` |
| `fin_suave()` | `FIN`: marca terminar el kit en curso, no empezar otro y quedar en HOME (READY) |
| `stop()` | `STOP`: activa `parar`; entre tramos de 0.5 s lanza `Falla("PARADA")` → FAULT |
| `reset(condicion_segura)` | Sale de FAULT/DONE solo si el operador confirma la condición segura; limpia buzón, lote y alarma → IDLE |
| `cargar_lote(lote)` | Acepta un lote `CLASIFICADO` solo si no hay RUN/WAIT |

**Un kit, pieza por pieza** (`start` → `_tomar` → `_transferir`):

1. `_tomar`: abre la pinza → va **sobre** la cuna (`_ir_sobre`: ruta alta y descenso hasta la altura de aproximación) → baja en recta al agarre → cierra con `apriete_rad` → sube en recta → comprueba `_sujeta` (si los dedos quedan más abiertos que lo comandado, hay pieza). Un **reintento**; si falla, `PICK_FALLIDO`.
2. `_transferir`: va a la pose de **espera** (fuera de la zona compartida) → publica `SOLICITUD` → espera `LIBRE` (estado WAIT) → `zona_propia = True` → va sobre la placa de entrega → comprueba que sigue sujetando → baja, **abre**, sube → vuelve a espera → `zona_propia = False` → publica `ENTREGADA` → espera `RECIBIDA`, `COLOCADA` y `ZONA_LIBRE`.
3. Al terminar las piezas: HOME, `KIT_LISTO` en `/linea/e2/kit`, el lote se consume (no se procesa dos veces) → DONE.

**Códigos de falla**

| Código | Cuándo |
|---|---|
| `PICK_FALLIDO` | Sin pieza tras los intentos, o se perdió en el trayecto |
| `PERDIDA_REFERENCIA` | No llegan `/joint_states`, el robot no alcanza el objetivo, la trayectoria baja de `z_minima`, hay autocolisión o no hay inversa |
| `TRANSFERENCIA_BLOQUEADA` | El Epson no contesta en 60 s o reporta `FALLA` |
| `MATERIAL_FALTANTE` | El lote no alcanza para la receta o no llega lote en modo ciclo |
| `RECETA_INVALIDA` | Receta desconocida |
| `PARADA` | Orden `STOP` o pérdida de autorización |

**`FIN` contra `STOP`**

| | `FIN` | `STOP` |
|---|---|---|
| Efecto | Termina el kit en curso con calma, deja el brazo en HOME y la estación en READY | Corta entre tramos (≤ 0.5 s) y deja FAULT con el brazo quieto y con torque |
| Cómo se retoma | `START` otra vez | `RESET --seguro` y luego `HOME` (o `RESET --seguro --home`, o el gesto de pulgar 3 s) |
| ¿Es paro de emergencia? | No | **Tampoco**: es un paro de software. La emergencia real es cortar la alimentación |

### 6.7 Protocolo con el Epson

Los mensajes de la línea son `std_msgs/String` con un objeto JSON. Con el Epson real viajan como líneas de texto por TCP (`protocolo_tcp.py`).

| # | Mensaje | De → a | Significa |
|---|---|---|---|
| 1 | `SOLICITUD` | P2 → Epson | Tengo la pieza; pido la zona de transferencia |
| 2 | `LIBRE` | Epson → P2 | Estoy fuera de la zona; puedes entrar |
| 3 | `ENTREGADA` | P2 → Epson | Dejé la pieza y salí |
| 4 | `RECIBIDA` | Epson → P2 | Pieza presente en mi herramienta (sensor o vacío) |
| 5 | `ZONA_LIBRE` | Epson → P2 | Salí de la zona |
| 6 | `COLOCADA` | Epson → P2 | En su nido y con la orientación verificada |
| — | `FALLA` | Epson → P2 | Útil ocupado, recogida fallida u orientación errónea |

Formato TCP: servidor en el PC (puerto 2001), el Epson es **cliente** (`OpenNet #201 As Client`), una línea ASCII terminada en CR LF con campos separados por `;`:

```text
PC -> Epson :  SOLICITUD;L001-01;union;1;3;E1        (msg;id;tipo;seq;total;receta)
Epson -> PC :  LIBRE;L001-01
```

`Ensamblador` junta los bytes del socket y entrega líneas completas; `decodificar` solo acepta `LIBRE`, `RECIBIDA`, `COLOCADA`, `ZONA_LIBRE` o `FALLA` con un `id`; lo demás se ignora con aviso. `Buzon` guarda los acuses aunque lleguen antes de ser esperados y solo entrega el del `id` pedido. `epson/InterfazP2.prg` es el ejemplo de SPEL+ de la interfaz del lado Epson; las rutinas `TomarDeTransferencia`, `ColocarEnNido` y `ZonaSegura` corresponden al programa propio del Epson.

### 6.8 Visión artificial por gestos (MediaPipe)

El paquete `pincher_gestos` da al operador una forma de mandar órdenes **sin tocar nada**: muestra la mano a una cámara y la estación reacciona. **No es la visión de la línea** (la clasificación de piezas es de la etapa 1); es la interfaz de operador.

**Qué modelo se usa.** *MediaPipe Hand Landmarker* de Google: un modelo preentrenado (`hand_landmarker.task`, variante `float16`, ~8 MB) que, dada una imagen, devuelve 21 puntos de la mano (muñeca y cuatro articulaciones por dedo) y si es mano izquierda o derecha. Se **descarga una sola vez** desde `storage.googleapis.com/mediapipe-models/hand_landmarker/...` con `instalar_gestos.sh` (o `asegurar_modelo()` en `detector.py` la primera vez que arranca el nodo) y se guarda en `~/.cache/pincher_gestos/`.

**Cómo se implementó** (de la imagen a la orden):

| Etapa | Archivo | Qué hace |
|---|---|---|
| 1. Captura | `fuentes.py` (`Fuente`) | Abre una cámara (índice), una URL (celular), un video o una imagen con OpenCV. Cámara y URL se leen en un **hilo** que conserva solo el último fotograma, para que el retraso no se acumule |
| 2. Detección | `detector.py` (`DetectorManos`) | Convierte BGR a RGB y llama a `HandLandmarker` en modo `VIDEO` (sigue la mano entre fotogramas y solo vuelve a buscarla si la pierde; confianza 0.6; una mano) |
| 3. Dedos | `dedos.py` | Con los 21 puntos decide qué dedos están extendidos, **solo con distancias**: índice, medio, anular y meñique abiertos si la punta está más lejos de la muñeca que su PIP (×1.08); pulgar abierto si la punta está más lejos de la base del meñique que su MCP. No depende de la orientación ni de qué mano es |
| 4. Interpretación | `decision.py` (`Interprete`) | Convierte el patrón (cinco 0/1: pulgar → meñique) o el conteo en una **regla** del YAML. Una orden sale solo si el gesto se **mantiene** `retencion_s`; luego hay que cambiar de gesto o bajar la mano; entre dos órdenes pasan 2 s (`STOP` no espera); un parpadeo de < 0.25 s no reinicia la cuenta; que la mano desaparezca **nunca** genera orden |
| 5. Publicación | `nodo.py` (`NodoGestos`) | Publica el mismo JSON que `ros2 run pincher_p2 orden` en `/linea/orden`, el estado en `/gestos/estado` y la imagen anotada en `/gestos/imagen` |
| 6. Imagen | `dibujo.py`, `visor_web.py` | Dibuja esqueleto, dedos contados, regla en curso con barra de avance y la última orden; la sirve como video MJPEG en `http://localhost:8090` |

**Dos hilos, una razón.** Un hilo captura y detecta tan rápido como pueda (`fps_max`, 30); un temporizador de ROS (`ciclo_hz`, 30 Hz) interpreta el último resultado y publica. Así, ni la cámara lenta ni un fallo del modelo tumban el nodo (`try/except` en cada bucle y `respawn=True` en el launch).

**Tabla de gestos** (se editan en `config/gestos.yaml`):

| Gesto | Orden | Se mantiene |
|---|---|---|
| Palma abierta (5 dedos) | `STOP` | 0.4 s |
| 1 dedo (índice) | `HOME` | 1.2 s |
| 2 dedos | `START E1` | 1.5 s |
| 3 dedos | `START E2` | 1.5 s |
| 4 dedos | `FIN` | 1.2 s |
| Solo el pulgar | `RESET` con condición segura y luego `HOME` | 3 s |
| Puño cerrado (0 dedos) | `START E1` en **modo ciclo** (kits sin fin hasta `FIN` o `STOP`) | 5 s |

La receta E3 y el ciclo de otras recetas se lanzan por consola: `ros2 run pincher_p2 orden START E3` y `ros2 run pincher_p2 orden START E2 --ciclo`.

> El detector **no es un paro de emergencia**: una mano mal detectada puede enviar o no una orden. Con `enviar:=false` el sistema informa qué enviaría sin publicar nada (ensayo).

### 6.9 Red: celular, navegador e IoT

**Celular como cámara.** Apps como DroidCam o IP Webcam convierten el celular en una cámara IP que sirve video MJPEG por HTTP (`http://IP_CELULAR:4747/video` o `:8080/video`). OpenCV lo abre como si fuera una cámara (`cv2.VideoCapture(url)`), así que `fuente:=http://...` basta. Requisitos: celular y VM en la **misma red Wi-Fi** y la VM con **adaptador puente** en VirtualBox. Antes de usar ROS: `curl -sI http://IP:4747/video | head -1` debe contestar `200`.

**Visor web.** `VisorWeb` es un servidor HTTP (`http.server`) en el puerto 8090 que emite `multipart/x-mixed-replace` (MJPEG). Cualquier navegador de la red lo abre en `http://IP_DE_LA_VM:8090`: sin DDS, sin Qt y sin instalar nada en el celular o la tableta del operador.

**Qué otros flujos de red hay.**

| Enlace | Protocolo | Puerto | Para qué |
|---|---|---|---|
| ROS 2 entre nodos y PCs | DDS (RTPS) sobre UDP | dinámico (dominio `ROS_DOMAIN_ID`) | Tópicos y servicios; dos computadores en la misma subred se ven solos |
| PC ⇄ Epson | TCP, líneas ASCII | 2001 | Protocolo de transferencia |
| Celular → PC | HTTP MJPEG | 4747 u 8080 | Cámara para los gestos |
| PC → navegador | HTTP MJPEG | 8090 | Ver la detección |

**Cómo sirve para IoT y trabajo remoto seguro del operador.**

- **Operar sin tocar la estación.** El operador no necesita acercarse al brazo ni a la botonera: un celular apuntando a la mano (o un teclado remoto) emite las mismas órdenes que la consola. La estación se supervisa desde un navegador con el video anotado y `/linea/e2/estado` (contadores, alarmas y estado), lo que la acerca a un esquema IoT/Industria 4.0: sensores y actuadores que hablan por red con mensajes simples (JSON).
- **Mantener a la persona fuera de la zona de riesgo.** El brazo y el Epson comparten una zona; con órdenes remotas el operador puede estar a distancia razonable, con la celda despejada, mientras ve la imagen.
- **Seguridad.** ROS 2 y el visor web no traen autenticación: el acceso remoto se hace por una **VPN** (por ejemplo WireGuard) o un túnel SSH, sin exponer los puertos a internet; DDS se limita a la red local con `ROS_LOCALHOST_ONLY=1` o un `ROS_DOMAIN_ID` propio, o con SROS2. El puente del Epson admite `ip_epson:=<IP>` para aceptar solo esa conexión. Los gestos requieren mantener la posición (retención) y mano visible, y **un gesto nunca reemplaza el paro de emergencia físico**.

### 6.10 Comunicación con los motores: del tópico al servo

`pincher_control/control_servo.py` (nodo `pincher_controller`, de la guía 06) conecta ROS 2 con los servos usando el **DynamixelSDK**. La cadena completa, de la estación al motor y de vuelta, es:

```mermaid
flowchart LR
  E["estacion2_p2<br/>trayectoria"] -->|"/pincher/command<br/>JointState, 50 Hz"| C["pincher_controller<br/>(rclpy)"]
  C -->|"DynamixelSDK<br/>protocolo 1.0"| U["U2D2 / USB serie<br/>1 Mbaud"]
  U -->|"bus TTL half-duplex"| S["AX-12A<br/>IDs 1 a 5"]
  S -->|"Present Position<br/>(lectura a 20 Hz)"| C
  C -->|"/joint_states"| E
```

| Elemento | Detalle |
|---|---|
| Parámetros | `motor_model` (`ax12a`/`xl430`), `use_hardware`, `port`, `baudrate` (1 000 000), `dxl_ids` [1..5], `joint_names`, `joint_signs` [1, −1, −1, −1, 1], `joint_offsets_rad`, `home_positions`, `moving_speed`, `torque_limit`, `read_rate_hz` |
| Entra | `/pincher/command` (`JointState`, radianes, nombres parciales válidos), `/pincher/profile_velocity` (`UInt32`) |
| Sale | `/joint_states` y `/pincher/status` |
| Servicios | `/pincher/home`, `/pincher/software_stop`, `/pincher/torque_enable` |
| Sin hardware | `use_hardware:=false`: el nodo simula el estado y publica `/joint_states` (sirve con RViz) |

`dynamixel_profiles.py` define los registros y la conversión de cada modelo (`MotorProfile`: AX-12A con protocolo 1.0, torque en 24, meta 30, velocidad 32, posición 36 y límite de torque 34; XL430 con protocolo 2.0, torque 64, meta 116, velocidad 112 y posición 132). `pincher_gui.py` es una ventana Tkinter con sliders y `scan_dynamixel.py` busca los IDs en el bus.

#### Qué ocurre con cada comando

1. **Recepción.** `command_callback` recibe el `JointState` (cintura, hombro, codo y muñeca) de la estación. La suscripción tiene una cola de 10 mensajes.
2. **Conversión.** Para cada articulación se pasa de radianes del URDF a unidades del servo:

   ```text
   rad_motor = ( q − offset ) / signo
   raw       = round( 512 + rad_motor · 1023 / radianes(300°) )        (AX-12A: 0 a 1023, centro 512, 1 cuenta = 0,29°)
   ```

   y se limita a 0–1023. La lectura hace la operación inversa: `q = signo·(raw − 512)/195,4 + offset`.
3. **Escritura.** Por cada articulación el controlador escribe el registro *Goal Position* del servo (`write2ByteTxRx`). Son **cuatro escrituras seguidas, una por servo**, y cada una espera la respuesta del servo; si falla se reintenta hasta 3 veces limpiando el puerto entre intentos.
4. **Movimiento.** Cada servo cierra su propio lazo de posición internamente (el controlador no implementa un PD en software) hacia la meta recibida, con la velocidad del registro *Moving Speed* (`moving_speed`). Como las metas llegan cada 20 ms y siguen la misma curva `s(τ)`, las cuatro articulaciones avanzan juntas.
5. **Lectura.** Un temporizador (`read_rate_hz`, 20 Hz) lee *Present Position* de los cinco servos, también uno por uno, convierte a radianes y publica `/joint_states`. La estación usa ese tópico para verificar que el brazo llegó.

#### Carga del bus

| Flujo | Frecuencia | Transacciones por segundo |
|---|---|---|
| Metas de cintura, hombro, codo y muñeca | 50 Hz × 4 servos | 200 escrituras |
| Posición actual de los cinco servos | 20 Hz × 5 servos | 100 lecturas |
| **Total** | | **≈ 300 transacciones con respuesta por segundo** |

Todas pasan por un solo puerto serie y por un nodo con un solo hilo (`rclpy.spin`): una lectura lenta retrasa las escrituras que siguen, y una escritura lenta retrasa el siguiente `/joint_states`. A 1 Mbaud, cada paquete tarda sobre el cable una fracción de milisegundo; el tiempo real de cada transacción lo domina el adaptador USB (temporizador de latencia del FTDI, que `scripts/preparar_puerto.sh` fija en 1 ms) y, cuando el adaptador se pasa a una máquina virtual, la virtualización del USB.

#### Cero del servo y cero del URDF

Con los AX-12A en su centro (512) el brazo queda recto hacia arriba. En el URDF, `q = 0` es una L: brazo superior a 72,7° sobre la horizontal y antebrazo horizontal, con el TCP en (251,5; 0; 190,5) mm. Para que la estación, Gazebo y el robot real usen la misma pose con los mismos números, el controlador suma el desfase `joint_offsets_rad` (ángulo del URDF que corresponde al servo centrado):

| Articulación | Offset AX-12A (rad) | Offset (°) |
|---|---|---|
| waist | 0 | 0 |
| shoulder | −0,3023 | −17,32 |
| elbow | −1,2685 | −72,68 |
| wrist | 0 | 0 |
| gripper | 0 | 0 |

- El `HOME` de la estación (q = [0, 0, 0, 0]) es la L: hombro en 453 y codo en 264 (valores del servo).
- El servicio `/pincher/home` del controlador lleva los servos al centro (brazo vertical, TCP a 415 mm de altura); no es el `HOME` de la estación.
- El perfil `xl430` no tiene offsets; se pueden fijar con `-p joint_offsets_rad:="[...]"` (cinco valores).

---

## 7. Arquitectura ROS 2

### 7.1 Grafo de nodos (estilo `rqt_graph`)

Óvalos = nodos, rectángulos = tópicos, flechas = quién publica y quién se suscribe. Verde: simulación; rosa punteado: robot real (solo uno de los dos corre a la vez); morado: entradas del operador.

![Grafo ROS 2](img/grafo_ros2.png)

Versión por bloques (Mermaid, se ve directamente en GitHub):

```mermaid
flowchart LR
  subgraph Operador
    G[gestos<br/>cámara + MediaPipe]
    O[orden_hmi<br/>consola]
    S[simulador_linea<br/>etapa 1 + Epson sim]
  end
  subgraph Estacion
    E[estacion2_p2<br/>máquina de estados]
    P[puente_epson<br/>TCP 2001]
  end
  subgraph Gazebo
    EG[escena_gz]
    B[pincher_gz_bridge]
    RG[ros_gz_bridge]
    GZ[(Gazebo)]
  end
  subgraph Real
    C[pincher_controller]
    M[(servos Dynamixel)]
  end
  EP[(Epson T3 SPEL+)]

  G -->|"/linea/orden"| E
  O -->|"/linea/orden, /linea/e1/lote"| E
  S -->|"/linea/e1/lote, /epson/respuesta"| E
  E -->|"/epson/solicitud"| S
  E -->|"/epson/solicitud"| P
  P -->|"/epson/respuesta"| E
  P <-->|"TCP"| EP
  E -->|"/pincher/command"| B
  E -.->|"/pincher/command"| C
  B -->|"/pincher/gz/*"| RG
  RG <--> GZ
  RG -->|"/joint_states"| E
  C -.->|"/joint_states"| E
  C <-.-> M
  E -->|"/linea/e2/estado, /linea/e2/kit"| EG
  E -->|"/pincher/command"| EG
  EG -->|"attach, detach"| RG
  EG -.->|"set_pose, poses"| GZ
```

### 7.2 Tópicos

| Tópico | Tipo | Publica | Se suscribe | Contenido |
|---|---|---|---|---|
| `/pincher/command` | `sensor_msgs/JointState` | `estacion2_p2` (o `lab5`, GUI, consola) | `pincher_gz_bridge`, `escena_gz`, `pincher_controller` | Posiciones objetivo en rad; nombres parciales (`waist`, `shoulder`, `elbow`, `wrist`, `gripper`) |
| `/joint_states` | `sensor_msgs/JointState` | `ros_gz_bridge` o `pincher_controller` | `estacion2_p2`, `robot_state_publisher`, `pincher_gz_bridge` | Posiciones medidas |
| `/pincher/gz/<j>` | `std_msgs/Float64` | `pincher_gz_bridge` | `ros_gz_bridge` | Un valor por articulación de Gazebo (7) |
| `/pincher/profile_velocity` | `std_msgs/UInt32` | `estacion2_p2` (si `velocidad_servo > 0`) | `pincher_controller` | Velocidad del servo |
| `/pincher/<pieza>/attach`, `/detach` | `std_msgs/Empty` | `escena_gz` | `ros_gz_bridge` → Gazebo | Soldar o soltar una pieza |
| `/linea/orden` | `std_msgs/String` (JSON) | `gestos`, `orden_hmi` | `estacion2_p2` | `{"cmd":"START","receta":"E1","ciclo":true}` |
| `/linea/e1/lote` | `std_msgs/String` (JSON) | `simulador_linea`, `orden_hmi` (o etapa 1) | `estacion2_p2`, `escena_gz` | `{"lote":"L001","estado":"CLASIFICADO","piezas":{"union":1,"tubo":2}}` |
| `/linea/e2/estado` | `String` (JSON) | `estacion2_p2` (cambio y 1 Hz) | `escena_gz`, `simulador_linea`, HMI | `estacion, estado, receta, lote, zona_p2, alarma, contadores` |
| `/linea/e2/alarma` | `String` (JSON) | `estacion2_p2` | HMI | `codigo`, `detalle` |
| `/linea/e2/registro` | `String` (JSON) | `estacion2_p2` | HMI (también CSV) | Evento con marca de tiempo |
| `/linea/e2/kit` | `String` (JSON) | `estacion2_p2` | `escena_gz`, etapa 3 | `KIT_LISTO` con piezas |
| `/linea/e2/epson/solicitud` | `String` (JSON) | `estacion2_p2` | `simulador_linea`, `puente_epson` | `SOLICITUD` o `ENTREGADA` |
| `/linea/e2/epson/respuesta` | `String` (JSON) | `simulador_linea`, `puente_epson` | `estacion2_p2`, `escena_gz` | `{"msg":"LIBRE","id":"L001-01"}` |
| `/gestos/estado` | `String` (JSON) | `gestos` | — | `mano, dedos, patron, regla, progreso, fps_camara, fps_deteccion` |
| `/gestos/imagen` | `sensor_msgs/Image` | `gestos` | `rqt_image_view` | Imagen anotada |
| `/gestos/simulado` | `String` | tú (`ros2 topic pub`) | `gestos` | Gesto escrito a mano: `'2'`, `'10000'`, `'ninguna'` |

### 7.3 Servicios

| Servicio | Tipo | Quién lo ofrece | Función |
|---|---|---|---|
| `/pincher/home` | `std_srvs/Trigger` | `pincher_gz_bridge` o `pincher_controller` | q = 0 |
| `/pincher/software_stop` | `Trigger` | ídem | Mantiene la posición y apaga el torque |
| `/pincher/torque_enable` | `std_srvs/SetBool` | ídem | Habilita o libera el torque |

### 7.4 Parámetros de los nodos

| Nodo | Parámetros |
|---|---|
| `estacion2_p2` | `config` (YAML de la celda), `simulacion` (true: finge la pieza en la pinza), `velocidad_servo` (−1 = usar el YAML), `registro_csv` (`~/pincher_p2_registro.csv`) |
| `puente_epson` | `direccion` (0.0.0.0), `puerto` (2001), `ip_epson` (vacío = cualquiera) |
| `simulador_linea` | `falla_en_pieza` (n.º de pieza en la que el «Epson» falla) |
| `escena_gz` | `config` (`escena.yaml`) |
| `gestos` | `fuente`, `modelo`, `ciclo_hz`, `fps_max`, `fps_imagen`, `ancho_max`, `video`, `puerto_web`, `mostrar`, `publicar_imagen`, `enviar`, `bucle`, `max_manos`, `confianza` |

### 7.5 Verificación con comandos

```bash
ros2 node list
ros2 topic list
ros2 topic info /linea/orden --verbose        # publicadores y suscriptores
ros2 topic echo /linea/e2/estado
ros2 topic echo /pincher/command --once
ros2 service list | grep pincher
ros2 param list /estacion2_p2
rqt_graph
ros2 run tf2_ros tf2_echo world gripper_bar   # posición real del TCP
gz topic -e -t /world/pincher_world/dynamic_pose/info -n 1    # poses de Gazebo
```

---

## 8. Diagramas de flujo

Estados de la estación (con modo ciclo y `FIN`):

![Estados](img/estados.png)

Flujo de un kit y manejo de fallas:

![Flujo de la estación 2](img/flujo_estacion2.png)

Modo ciclo, `FIN` y `STOP`:

![Modo ciclo](img/flujo_ciclo.png)

Protocolo de transferencia con el Epson:

![Protocolo](img/protocolo.png)

Escena de Gazebo (agarre de piezas):

![Escena de Gazebo](img/escena_gazebo.png)

Planta de la escena de Gazebo (generada por `scripts/plano_escena.py`):

![Planta de la escena](img/planta_escena.png)

Flujo de una orden por gestos:

```mermaid
flowchart TD
  A[Fotograma de la cámara o del celular] --> B[MediaPipe: 21 puntos de la mano]
  B --> C{¿Hay mano?}
  C -- no --> N[Sin gesto: no se envía nada]
  C -- sí --> D[Dedos extendidos: patrón de 5 bits]
  D --> E{¿Coincide con una regla del YAML?}
  E -- no --> N
  E -- sí --> F{¿Se mantuvo retención_s?}
  F -- no --> N
  F -- sí --> G{¿Pasó el enfriamiento de 2 s?<br/>STOP no espera}
  G -- no --> N
  G -- sí --> H[Publica JSON en /linea/orden]
  H --> I[estacion2_p2 ejecuta HOME, START, FIN, STOP o RESET]
```

Las fuentes `.dot` están en `docs/` y se regeneran con `dot -Tpng -Gdpi=130 docs/<archivo>.dot -o img/<archivo>.png`.

---
## 9. Uso

### 9.1 Descomprimir y compilar

```bash
cd ~
unzip Proyecto_P2_Estacion2.zip                       # crea ~/Proyecto_P2
~/Proyecto_P2/03_estacion_orientacion_Epson_Pincher/scripts/crear_workspace.sh
source /opt/ros/lyrical/setup.bash && source ~/proyecto_ws/install/setup.bash
```

Recompilar tras agregar archivos o paquetes (editar un `.py` existente no lo exige):

```bash
cd ~/proyecto_ws && colcon build --symlink-install
cd ~/proyecto_ws && colcon build --symlink-install --packages-select pincher_p2     # un solo paquete
```

### 9.2 Pruebas automáticas (sin ROS ni Gazebo)

```bash
cd ~/Proyecto_P2/03_estacion_orientacion_Epson_Pincher/ros2_ws/src
(cd pincher_p2     && python3 -m pytest -q test)       # 71 pruebas
(cd pincher_gazebo && python3 -m pytest -q test)       # 46 pruebas
(cd pincher_gestos && python3 -m pytest -q test)       # 48 pruebas
cd ~/Proyecto_P2/03_estacion_orientacion_Epson_Pincher && python3 scripts/verificar_celda.py   # valida la celda
```

### 9.3 Simulación completa en Gazebo (cuatro terminales)

| Terminal | Comando | Qué hace |
|---|---|---|
| 1 | `ros2 launch pincher_gazebo bringup.launch.py modo:=gazebo escena:=true` | Gazebo con la escena, el robot, los puentes, `escena_gz` y RViz |
| 2 | `ros2 launch pincher_p2 estacion2.launch.py` | La estación y el `simulador_linea` (hace de etapa 1 y de Epson) |
| 3 | `ros2 run pincher_p2 orden HOME` y `ros2 run pincher_p2 orden START E1` | Órdenes |
| 4 | `ros2 topic echo /linea/e2/estado` | Ver el estado |

Opciones del `launch` del robot: `gui:=false` (sin ventana), `rviz:=false`, `use_meshes:=false`, `gz_extra:="--render-engine ogre"`.
Opciones de `estacion2.launch.py`: `simulacion:=true|false`, `sim_linea:=true|false`, `puente_epson:=true|false`.

### 9.4 Órdenes de la estación (rutinas automáticas)

```bash
ros2 run pincher_p2 orden HOME                     # IDLE → READY, brazo en q = 0
ros2 run pincher_p2 orden START C0                 # kit con todo el lote
ros2 run pincher_p2 orden START E1                 # un kit E1: unión, tubo, tubo
ros2 run pincher_p2 orden START E2                 # codo, tubo, tubo
ros2 run pincher_p2 orden START E3                 # tee, tubo, tubo
ros2 run pincher_p2 orden START E1 --ciclo         # kits sin fin, uno por cada lote nuevo
ros2 run pincher_p2 orden START E1 --ciclo 5       # cinco kits y se detiene
ros2 run pincher_p2 orden FIN                      # termina el kit en curso y queda en HOME (READY)
ros2 run pincher_p2 orden STOP                     # parada inmediata: FAULT
ros2 run pincher_p2 orden RESET --seguro           # sale de FAULT o DONE (confirmando que la celda está segura)
ros2 run pincher_p2 orden RESET --seguro --home    # lo mismo y manda el brazo a HOME (queda en READY)
ros2 run pincher_p2 orden LOTE L001 union=1 tubo=2 # lote manual (sustituye a la etapa 1)
```

- Al terminar un kit la estación queda en `DONE` con el brazo en HOME; se puede lanzar otro `START` directamente si llegó un lote nuevo. Sin lote, el `START` se rechaza y se queda en READY (sin FAULT).
- Ante una falla el brazo **no se mueve solo**: queda quieto con torque; el operador revisa, confirma y envía `RESET --seguro`.
- Con `--ciclo` la estación espera un lote entre kit y kit (`seguridad.timeout_lote_s`, 60 s); si no llega, `MATERIAL_FALTANTE`.

Para probar fallas del Epson:

```bash
ros2 launch pincher_p2 estacion2.launch.py sim_linea:=false          # terminal 2
ros2 run pincher_p2 simulador_linea --ros-args -p falla_en_pieza:=2   # terminal 5: falla en la 2.ª pieza
```

### 9.5 Movimiento manual del Pincher (sin la estación)

`/pincher/command` es la interfaz de bajo nivel (no revisa nada); sirve para probar el modelo:

```bash
# una articulación (radianes)
ros2 topic pub --once /pincher/command sensor_msgs/msg/JointState "{name: [waist], position: [0.5]}"
# varias a la vez
ros2 topic pub --once /pincher/command sensor_msgs/msg/JointState \
  "{name: [waist, shoulder, elbow, wrist], position: [0.3, 0.4, 0.2, -0.3]}"
# abrir y cerrar la pinza (mayor = más abierta; 1.20 rad deja 40 mm entre dedos)
ros2 topic pub --once /pincher/command sensor_msgs/msg/JointState "{name: [gripper], position: [1.2]}"
ros2 topic pub --once /pincher/command sensor_msgs/msg/JointState "{name: [gripper], position: [0.0]}"
# servicios
ros2 service call /pincher/home std_srvs/srv/Trigger "{}"
ros2 service call /pincher/software_stop std_srvs/srv/Trigger "{}"
ros2 service call /pincher/torque_enable std_srvs/srv/SetBool "{data: true}"
# GUI de sliders
ros2 run pincher_control pincher_gui
```

El formato del mensaje es `sensor_msgs/msg/JointState`: `name` es una lista de nombres (`waist`, `shoulder`, `elbow`, `wrist`, `gripper`) y `position` la lista de ángulos en **radianes** en el mismo orden; se permite enviar solo algunas.

Con la escena activa, un comando manual también funciona con las piezas: `escena_gz` solo observa `/pincher/command`.

Agarrar una pieza a mano en Gazebo (prueba de la escena): poner el TCP sobre la cuna, abrir, bajar, cerrar (`gripper` < 0.30) y esperar `attach {pieza}` en el log de `escena_gz`.

```bash
ros2 topic pub --once /pincher/pieza_union/attach std_msgs/msg/Empty "{}"      # forzar soldadura
ros2 topic pub --once /pincher/pieza_union/detach std_msgs/msg/Empty "{}"      # soltar
```

### 9.6 Gestos

```bash
ros2 launch pincher_gestos gestos.launch.py fuente:=0                          # webcam
ros2 launch pincher_gestos gestos.launch.py fuente:=http://IP_DEL_CELULAR:4747/video    # celular (DroidCam)
ros2 launch pincher_gestos gestos.launch.py fuente:=ninguno                    # sin cámara
ros2 launch pincher_gestos gestos.launch.py enviar:=false                      # ensayo: no publica
firefox http://localhost:8090                                                  # ver la detección
ros2 topic pub --once /gestos/simulado std_msgs/String "{data: '2'}"           # gesto escrito a mano
ros2 topic echo /gestos/estado
```

Argumentos del launch: `fuente`, `enviar`, `mostrar`, `publicar_imagen`, `modelo`, `fps_max`, `fps_imagen`, `ancho_max`, `puerto_web`. El log informa cada 5 s los fps de cámara y de detección: si `cámara` es baja el cuello de botella es el celular o la red; si es `detección`, el computador (`ancho_max:=320`).

En VirtualBox, la webcam del anfitrión se pasa con `VBoxManage controlvm "<nombre de la VM>" webcam attach .1` (VM encendida).

### 9.7 Registro y análisis

La estación escribe un CSV (`~/pincher_p2_registro.csv`, parámetro `registro_csv`) con cada evento (`INICIO_KIT`, `PICK_OK`, `SOLICITUD`, `TRANSFERENCIA_OK`, `KIT_LISTO`, `FALLA`, ...):

```bash
python3 ~/Proyecto_P2/09_pruebas_resultados/analizar_registro.py ~/pincher_p2_registro.csv
```

Usar un archivo distinto para simulación y para el robot (`--ros-args -p registro_csv:=...`).

### 9.8 Regenerar planos, diagramas y la escena

```bash
cd ~/Proyecto_P2/03_estacion_orientacion_Epson_Pincher
python3 scripts/verificar_celda.py              # valida la celda y regenera planta_celda.png, alzado_poses.png y la plantilla A3
python3 scripts/graficar_recorrido.py E1        # recorrido del TCP (E1, E2 o E3)
python3 scripts/plano_escena.py                 # planta de la escena de Gazebo
python3 scripts/generar_cad.py                  # STL de las cunas y el nido
dot -Tpng -Gdpi=130 docs/grafo_ros2.dot -o img/grafo_ros2.png
cd ros2_ws/src/pincher_gazebo && python3 -m pincher_gazebo.mundo    # regenera worlds/escena.sdf
```

---

## 10. Dónde modificar cada cosa

Todos los cambios de esta tabla se hacen **editando el archivo en el repositorio** (el workspace usa enlaces simbólicos). Si el cambio es de un `.sdf` generado, hay que regenerar el mundo.

### 10.1 Estación y robot

| Quiero cambiar... | Archivo | Qué tocar |
|---|---|---|
| Posición de una cuna o placa | `pincher_p2/config/estacion2.yaml` → `puestos` **y** `pincher_gazebo/config/escena.yaml` → `puestos` | `radio`, `azimut`, `z`. Deben coincidir (hay una prueba que las compara) |
| Altura de aproximación sobre cada puesto | `estacion2.yaml` | `altura_aprox` (m) |
| Qué placa usa cada tipo de pieza | `estacion2.yaml` | `piezas.<tipo>.puesto_entrega` (`entrega_por_receta` es solo respaldo) |
| Contenido de las recetas | `estacion2.yaml` | `recetas` (E1, E2, E3) |
| Ancho y altura de agarre de una pieza | `estacion2.yaml` | `piezas.<tipo>.ancho_agarre_m`, `altura_agarre_m` |
| Apertura de la pinza | `estacion2.yaml` | `pinza.abierta_rad` (1.20 rad = 40 mm entre dedos) |
| Fuerza de apriete y umbral de «hay pieza» | `estacion2.yaml` | `pinza.apriete_rad`, `umbral_pieza_rad` |
| Pose HOME y de espera | `estacion2.yaml` | `poses_articulares.home`, `espera` (rad) |
| Altura mínima segura | `estacion2.yaml` | `seguridad.z_minima` |
| Plazos (Epson, lote), reintentos, tolerancias | `estacion2.yaml` | `seguridad.*` |
| Velocidad máxima de las trayectorias | `pincher_p2/pincher_p2/trayectoria.py` | `V_MAX` (rad/s), `T_MIN`, `DT`; para rectas `v_lin` en `lineal()` |
| Tamaño de cada tramo (latencia de `STOP`) | `estacion2.yaml` | `seguridad.trozo_s` |
| Límites articulares de la estación | `pincher_p2/pincher_p2/cinematica.py` | `LIMITES` |
| Dimensiones del robot (FK/IK) | `cinematica.py` **y** `pincher_description/urdf/robot.xacro` | `D1`, `LM`, `L2X`, `L3`, `L4` / `L1…L4`, `Lm` |
| Autocolisión | `cinematica.py` | `AUTOCOLISION_M`, `BASE_RADIO_M` |
| Cómo se mueve entre puestos (ruta alta, giro) | `pincher_p2/pincher_p2/secuencia.py` | `_ir_q_alto`, `_ir_sobre`, `GIRO_MIN_RAD` |
| Orden de las piezas | `secuencia.py` / `celda.py` | `Estacion._tomar`, `_transferir`; `Celda.secuencia` |
| Tipos de pieza | `celda.py` `TIPOS` y `escena.py` `TIPOS` | y los YAML |
| Velocidad del servo (robot real) | `estacion2.yaml` → `seguridad.velocidad_servo` o `-p velocidad_servo:=` | registro *Profile Velocity*; 0 = no se envía |
| Puerto, IP y puerto TCP del Epson | `ros2 launch ... puente_epson:=true` y `--ros-args -p puerto:=2001 -p ip_epson:=<IP>` | parámetros de `puente_epson` |
| Formato de los mensajes con el Epson | `protocolo_tcp.py` (`CAMPOS`, `RESPUESTAS`) y `epson/InterfazP2.prg` | deben coincidir |
| Formato de las órdenes | `orden.py` (`construir`) y `nodo.py` (`_cb_orden`, `_trabajador`) | |
| Tópicos de la línea | `nodo.py` (`LineaROS.CANALES`, suscripciones) | |

### 10.2 Controlador, Pincher y Gazebo

| Quiero cambiar... | Archivo | Qué tocar |
|---|---|---|
| Ganancias del controlador simulado | `pincher_gazebo/urdf/pincher_gz.urdf.xacro` | `p_gain`, `d_gain` de cada `JointPositionController` |
| Masas, inercias y amortiguamiento | mismo archivo | `<mass>`, `<inertia>`, `<dynamics damping>` |
| Malla del Pincher (STL) | `pincher_description/meshes/` y las líneas `mesh=` en el xacro | cambiar el archivo o la macro `visual_mesh_or_box` |
| Colisión de los dedos | `pincher_gz.urdf.xacro` | macro `colision_dedo` (caja y `mu`) |
| Mesa, gravedad, paso de física, luz | `pincher_gazebo/worlds/pincher_world.sdf` | `<size>` de la mesa, `<physics>`, `<light>`; gravedad (por defecto −9.8) con `<gravity>0 0 -9.8</gravity>` dentro de `<world>` |
| Cantidad, color y masa de las piezas | `pincher_gazebo/config/escena.yaml` → `piezas`, `inventario_inicial` | `modelos`, `radio`, `alto`, `masa`, `color`. **Si se agregan modelos hay que agregar su `soldadura` en el xacro y sus tópicos en `gazebo.launch.py`** |
| Bandejas, almacén oculto, Epson, nido | `escena.yaml` → `entrada`, `epson`, `nido_epson` | posiciones, escala del Epson, ranuras |
| Cuándo se agarra o se suelta una pieza | `escena.yaml` → `agarre` | `radio_xy_m`, `altura_max_m`, `gripper_cerrado_bajo_rad`, `espera_cierre_s`, `liberar_m` |
| Cuándo se recoloca una pieza caída | `escena.yaml` → `vigilancia` | `reposo_s`, `tolerancia_xy_m`, `inclinacion_max_deg`, `brazo_cerca_m` |
| Tiempos de reposición | `escena.yaml` → `entrada` | `espera_reposicion_s`, `retiro_nido_s`, `caida_m` |
| Fricción de las piezas | `pincher_gazebo/pincher_gazebo/mundo.py` (`_cuerpo_pieza`) | `<mu>`, centro de masa (`-0.35*h`), `velocity_decay` |
| Mapeo de los dedos | `pincher_gazebo/pincher_gazebo/mapeo.py` | `DEDO_OFFSET`, `DEDO_GANANCIA` |
| Puentes ROS ↔ Gazebo | `pincher_gazebo/launch/gazebo.launch.py` | listas `puentes`, `puentes_escena`, `piezas` |

Después de cambiar `escena.yaml` o `mundo.py`: `python3 -m pincher_gazebo.mundo` y reiniciar Gazebo. Después de cambiar posiciones de puestos: `python3 scripts/verificar_celda.py` y `pytest`.

### 10.3 Gestos

| Quiero cambiar... | Archivo | Qué tocar |
|---|---|---|
| Qué gesto envía qué orden | `pincher_gestos/config/gestos.yaml` | `reglas.por_conteo`, `reglas.por_patron` |
| Tiempo que hay que mantener un gesto | mismo archivo | `retencion_s` |
| Espera entre órdenes y tolerancia a parpadeos | mismo archivo | `enfriamiento_s`, `tolerancia_s` |
| Criterio de dedo extendido | `pincher_gestos/pincher_gestos/dedos.py` | `margen` (1.08) |
| Modelo de manos y confianza | `detector.py`, launch (`modelo:=`), `confianza` | |
| Fuente de imagen | argumento `fuente:=` | índice, URL, video, imagen o `ninguno` |
| Puerto del visor web | argumento `puerto_web:=` | 0 lo desactiva |

### 10.4 Formatos de órdenes y mensajes

| Mensaje | Tópico | Ejemplo |
|---|---|---|
| Orden | `/linea/orden` | `{"cmd":"START","receta":"E1","ciclo":true,"max_kits":5}` |
| Orden de reset | `/linea/orden` | `{"cmd":"RESET","condicion_segura":true,"luego_home":true}` |
| Lote | `/linea/e1/lote` | `{"lote":"L001","estado":"CLASIFICADO","piezas":{"union":2,"codo":2,"tee":2,"tubo":4}}` |
| Orden directa por terminal | — | `ros2 topic pub --once /linea/orden std_msgs/msg/String "{data: '{\"cmd\":\"HOME\"}'}"` |
| Respuesta del Epson | `/linea/e2/epson/respuesta` | `{"msg":"RECIBIDA","id":"L001-01"}` |

---

## 11. Del simulador al robot real

El código de la estación **no cambia** entre simulación y robot real: ambos hablan con `/pincher/command` y `/joint_states`. Lo que cambia es quién está al otro lado de esos tópicos y lo que la simulación fingía.

### 11.1 Conexión

1. **Alimentación y bus.** Fuente de 12 V al Pincher; adaptador USB (U2D2 o USB2Dynamixel) al PC; servos en cadena (ID 1 a 5, 1 Mbaud). Verificar `ls -l /dev/ttyUSB*` y estar en el grupo `dialout`. El script `scripts/preparar_puerto.sh` da permisos al puerto, fija el temporizador de latencia en 1 ms y avisa si ya hay un `control_servo` abierto:
   ```bash
   ~/Proyecto_P2/03_estacion_orientacion_Epson_Pincher/scripts/preparar_puerto.sh /dev/ttyUSB0
   ros2 run pincher_control scan_dynamixel --ros-args -p protocol_version:=1.0 -p max_id:=10    # deben salir los IDs 1 a 5
   ```
   En una máquina virtual el adaptador se pasa al invitado desde Dispositivos, USB, FTDI.
2. **Controlador.** En lugar de Gazebo:
   ```bash
   ros2 launch pincher_gazebo bringup.launch.py modo:=real motor_model:=ax12a port:=/dev/ttyUSB0
   ```
   (`motor_model` es `ax12a` o `xl430` según los servos).
3. **Estación.**
   ```bash
   ros2 launch pincher_p2 estacion2.launch.py simulacion:=false sim_linea:=false puente_epson:=true
   ```
   `simulacion:=false` hace que la estación **lea la posición real de la pinza** para saber si sostiene una pieza; `sim_linea:=false` quita el simulador; `puente_epson:=true` abre el servidor TCP (puerto 2001).
4. **Epson.** Cargar `InterfazP2.prg` en EPSON RC+ (cliente TCP a la IP del PC y puerto 2001, OpenNet #201), completar `ZonaSegura`, `TomarDeTransferencia` y `ColocarEnNido`. PC y controlador del Epson en la misma red (por ejemplo `192.168.0.x`). Con `-p ip_epson:=<IP>` el puente rechaza otras conexiones.
5. **Lotes.** Mientras no esté la etapa 1: `ros2 run pincher_p2 orden LOTE L001 union=1 tubo=2`.

**Prueba del brazo real sin Epson ni etapa 1.** Se deja el simulador de línea (que hace de etapa 1 y de Epson) y no se abre el puente TCP:

```bash
ros2 launch pincher_gazebo bringup.launch.py modo:=real motor_model:=ax12a port:=/dev/ttyUSB0 rviz:=false   # terminal 1
ros2 launch pincher_p2 estacion2.launch.py simulacion:=true                                                   # terminal 2
ros2 run pincher_p2 orden HOME                                                                                # terminal 3
ros2 run pincher_p2 orden START E1
```

Con `simulacion:=true` el sensor de pieza de la pinza sigue fingido. Gazebo y el robot real no corren a la vez: usan los mismos tópicos. Para apagar el torque al terminar (el brazo cae; sostenerlo): `ros2 service call /pincher/torque_enable std_srvs/srv/SetBool "{data: false}"`.

### 11.2 Qué cambia respecto a Gazebo

| Aspecto | Gazebo | Robot real |
|---|---|---|
| Control de las articulaciones | PID de Gazebo (`JointPositionController`) con ganancias del xacro | Posición del Dynamixel; velocidad con el registro *Profile Velocity* (`velocidad_servo`) |
| Cero de las articulaciones | q = 0 es la L | Servo en 512 es el brazo vertical; el controlador compensa con `joint_offsets_rad`, así q = 0 también es la L |
| Bus de datos | Sin pérdidas | Pueden fallar lecturas y escrituras (más con USB de máquina virtual); el controlador reintenta 3 veces |
| Detección de pieza en la pinza | **Fingida** (`simulacion:=true`): si se comanda cerrar, se supone pieza | **Real**: `_sujeta` compara la posición de los dedos con lo comandado; hay que ajustar `apriete_rad` y `umbral_pieza_rad` |
| Soldadura pieza–pinza | `DetachableJoint` (`escena_gz`) | No existe: la sujeta la fricción de los dedos. `escena_gz` no corre |
| Posición de los puestos | Exacta | Hay que **calibrar** `radio`, `azimut` y `z` con el robot (error ≤ 2 mm) |
| Gravedad y holguras | Ideales | El brazo cede por gravedad (subir `z` unos mm), hay juego mecánico y límites de par |
| Etapa 1 y Epson | `simulador_linea` y teletransporte | Etapa 1 real y Epson real por TCP |
| `STOP` | Software | Software; la emergencia real es cortar la alimentación |
| Piezas | Cilindros de 27 mm | Piezas de tubería reales: **medir** y ajustar `ancho_agarre_m` y `altura_agarre_m` |
| Tiempos | Del simulador | Medidos; el movimiento incluye asentamiento real |

### 11.3 Cambios de comandos y de configuración

| Para pasar de... a... | Cambio |
|---|---|
| Gazebo → real | `bringup.launch.py modo:=real ...` en lugar de `modo:=gazebo escena:=true`; `estacion2.launch.py simulacion:=false sim_linea:=false puente_epson:=true` |
| Pinza | Verificar el sentido: `ros2 topic pub --once /pincher/command sensor_msgs/msg/JointState "{name: [gripper], position: [0.6]}"` debe **abrir**; si cierra, corregir el último valor de `joint_signs` en `control_servo.py`. Medir el ancho entre dedos con calibrador y ajustar `pinza.desfase_dedo_m` |
| Velocidad | `seguridad.velocidad_servo` en el YAML (o `-p velocidad_servo:=`) |
| Piezas | Medir ≥ 5 por tipo y actualizar `piezas.*` |
| Puestos | Calibrar uno a uno con la pinza sin pieza, 20 mm por encima, a velocidad baja; error radial → `radio`; lateral → `azimut` (1° ≈ 2.2 mm a 125 mm); vertical → `z` |
| Registro | Un CSV distinto para el robot |

---

## 12. Pruebas y resultados

### 12.1 Pruebas automáticas (sin ROS ni Gazebo)

| Paquete | Pruebas | Qué cubren |
|---|---|---|
| `pincher_p2` | 71 | Cinemática directa/inversa e ida y vuelta, límites y autocolisión, trayectorias quínticas y rectas, validación de la celda, máquina de estados (kits, `FIN`, `STOP`, `RESET`, ciclo, fallas, reintentos), protocolo TCP, buzón, órdenes, alturas de aproximación, giro de cintura solo con el TCP alto, cuatro puestos de entrega y el cero del servo del robot real (offsets) |
| `pincher_gazebo` | 46 | Mapeo de comandos y dedos, xacro y mundo generados (piezas sueltas al arrancar, 10 soldaduras), lógica de la escena (reparto, agarre, entrega, reposición, vigilancia), geometría de bandejas, placas y alcance del Epson |
| `pincher_gestos` | 48 | Cuenta de dedos con manos sintéticas, reglas, retención, enfriamiento y tolerancia, fuentes de imagen, visor web, nodo con `rclpy` simulado |

En total, 165 pruebas que revisan la lógica sin usar el robot.

### 12.2 Verificaciones de la celda

| Verificación | Resultado |
|---|---|
| `verificar_celda.py` | Celda válida; separación mínima entre cunas 86.3 mm (dedos abiertos: 40 mm) |
| `graficar_recorrido.py` | Tiempos de movimiento con robot ideal: E1 106 s, E2 119 s, E3 131 s |

### 12.3 Simulación en Gazebo

La secuencia de la estación (recetas, modo ciclo, `FIN`, `STOP` y recuperación con `RESET`) se ejecuta en Gazebo con el Epson simulado por `simulador_linea`. Las piezas tienen física y el agarre y el soltado los resuelve `escena_gz`.

### 12.4 Robot real

Con el PhantomX Pincher X100 real se comprobó la detección de los cinco servos, la interfaz gráfica de `pincher_control`, la pose `HOME` de la estación (la L) tras aplicar los offsets del cero y el agarre y traslado de un objeto controlado desde ROS 2. En la secuencia de la foto, el brazo parte vertical, una persona acerca un bolígrafo a la pinza, que lo sujeta, y el brazo lo traslada.

| Brazo vertical | Agarre | Traslado |
|---|---|---|
| ![Brazo vertical](img/pincher_real_1_vertical.jpg) | ![Agarre](img/pincher_real_2_agarre.jpg) | ![Traslado](img/pincher_real_3_traslado.jpg) |

El movimiento del brazo real fue a saltos: la causa fue el bus de comunicación con los servos corriendo a través de una máquina virtual (secciones 6.10 y 16).

### 12.5 Gestos y órdenes

Las órdenes `HOME`, `START`, `FIN`, `STOP` y `RESET` funcionan por consola (`orden`) y por gestos (cámara o celular con MediaPipe). La estación recibe ambas por el mismo tópico `/linea/orden` y decide si puede ejecutarlas según su estado.

---

## 13. Video

Video explicativo y demostración del proyecto: **https://youtu.be/2gzamDJuYDU**

El video inicia con la [introducción de LabSIR](https://drive.google.com/file/d/1wSxw7m7n5hXOtkc8C0H0lLAxTx3BqQSe/view?usp=sharing).

---

## 14. Limitantes y mejoras

### 14.1 Limitantes

| Limitante | Efecto |
|---|---|
| **Alcance del Pincher con la pinza hacia abajo (~16 cm)** | Las cunas y las placas deben estar sobre un arco de 15 cm; no caben en línea recta a 50 cm. Las bandejas y el Epson se alimentan «por la línea» (caja negra y teletransporte) |
| **Sin giro de muñeca (4 DOF)** | La orientación de la pieza solo cambia por el rumbo entre puestos y por la inclinación φ |
| **Carga útil de 50 g** y repetibilidad ~5 mm | Piezas livianas; la calibración de puestos es crítica |
| **Detección de pieza fingida en Gazebo** | Solo se prueba con el robot real |
| **Bus de comunicación con los servos** | Con el adaptador USB dentro de una máquina virtual el bus no sostiene las ~300 transacciones por segundo del controlador y el brazo real se mueve a saltos (secciones 6.10 y 16) |
| **Sin colisión del brazo con la escena** | RViz y Gazebo no detectan choques del brazo contra cunas, bandejas o Epson; la autocolisión se calcula con la cinemática |
| **`STOP` es de software** | El tramo en curso (≤ 0.5 s) termina; la emergencia es cortar la alimentación |
| **Gestos con MediaPipe** | Depende de luz, distancia y cámara; no es un paro de emergencia |
| **Red sin autenticación** | ROS 2 y el visor web son abiertos en la red local |
| **Epson real** | Dibujado a escala 1.5 como figura estática; la conexión con el Epson real queda fuera de la simulación |
| **Etapa 1 y visión de clasificación** | No están en este repositorio: caja negra |
| **Gazebo en máquina virtual** | Rendimiento limitado; algunos equipos necesitan `--render-engine ogre` |

### 14.2 Mejoras

**Comunicación con los motores** (sección 6.10):

- **Una sola trama para todas las metas.** Enviar las cuatro posiciones objetivo con la instrucción *Sync Write* del protocolo 1.0 (`GroupSyncWrite` del DynamixelSDK) en lugar de cuatro escrituras: de 200 a 50 transacciones por segundo, y las cuatro articulaciones reciben su meta en el mismo instante.
- **Separar lectura y escritura.** Usar un `MultiThreadedExecutor` con grupos de callbacks distintos, o un hilo propio para la lectura, de modo que una lectura lenta no retrase una meta.
- **Cola de tamaño 1 en `/pincher/command`.** Descartar las metas viejas en lugar de ejecutarlas tarde cuando el bus se atrasa.
- **Menos tráfico.** Bajar `HZ_COMANDO` a 20–25 Hz (los puntos de la trayectoria están cada 0,1 s y se interpolan) y `read_rate_hz` según lo que necesite la verificación de llegada.
- **Conexión directa.** Conectar el U2D2 al computador que corre el controlador (Linux nativo o Raspberry Pi 5), sin USB virtualizado, con el temporizador de latencia en 1 ms (`preparar_puerto.sh`).
- **Medir.** Comparar con `ros2 topic hz /joint_states` y con el log del controlador antes y después de cada cambio.

**Estación y línea:**

- Cámara para verificar la orientación de cada pieza y entregar el kit en un solo paso.
- Detección real de pieza con la corriente o el error de posición del servo de la pinza.
- Colisiones del brazo con la escena (modelo de colisión del xacro) para planeación segura y planificador con MoveIt 2 en lugar de rutas altas fijas.
- HMI gráfica (tablero web con `rosbridge` o MQTT) con los estados, contadores y alarmas, y tablero común de las estaciones.
- Autenticación y cifrado: SROS2, VPN y visor web con credenciales.
- Gestos más robustos (dos manos, confirmación con voz) y reconocimiento de piezas con cámara en la etapa 2.
- Integración completa con las otras tres estaciones y pruebas de línea.

---

## 15. Problemas frecuentes

| Síntoma | Causa y acción |
|---|---|
| Gazebo no abre o se cierra | Máquina virtual sin 3D: `gz_extra:="--render-engine ogre"` o `export LIBGL_ALWAYS_SOFTWARE=1`; sin ventana: `gui:=false` |
| `QStandardPaths`, pantalla negra o error de Wayland | `export QT_QPA_PLATFORM=xcb` antes del `launch` |
| El robot aparece sin mallas en Gazebo | Falta `GZ_SIM_RESOURCE_PATH`: lo fija el `launch`; probar `use_meshes:=false` |
| `PERDIDA_REFERENCIA: no llegan /joint_states` | Gazebo o el bringup no corren, o la terminal cargó otro workspace |
| El brazo oscila o se queda atrás en Gazebo | Ajustar `p_gain`/`d_gain` en `pincher_gz.urdf.xacro` |
| `HOME` o `START` contestan `no ejecutado (FAULT)` | La estación quedó en FAULT. Causa: última línea `FALLA` de `~/pincher_p2_registro.csv`. Salir con `orden RESET --seguro --home` |
| `PERDIDA_REFERENCIA: el robot no alcanzó el objetivo (<articulación> error X rad)` | No llegó a 0.06 rad (0.15 rad si ya estaba quieto) en 4 s: ganancia baja o choque con la escena (Gazebo), servo atascado (real) |
| `PERDIDA_REFERENCIA: la trayectoria baja de la altura mínima segura` | Una pose del YAML dejaría el TCP bajo `z_minima`; revisar `z`, `altura_agarre_m` y `altura_aprox` |
| `PERDIDA_REFERENCIA: la trayectoria choca con el propio robot` | Cambiar la pose; `inversa` ya descarta las soluciones que se chocan |
| `MATERIAL_FALTANTE` | No hay lote `CLASIFICADO` o no alcanza para la receta: `orden LOTE ...` o esperar al simulador |
| `/pincher/command` mueve el robot pero la estación da FAULT | Es normal: ese tópico no revisa nada; la estación verifica altura, llegada, protocolo y estado |
| Las piezas no aparecen o no se mueven | Falta `escena:=true` o no vive `escena_gz` (`ros2 node list \| grep escena_gz`); regenerar con `python3 -m pincher_gazebo.mundo` |
| Una pieza se queda pegada a la pinza | `ros2 topic pub --once /pincher/<pieza>/detach std_msgs/msg/Empty "{}"` |
| `No llegan poses de Gazebo` en `escena_gz` | `gz topic -e -t /world/pincher_world/dynamic_pose/info -n 1` debe imprimir poses |
| Dos robots en RViz | Hay dos `launch` activos; cerrar el que sobra |
| `ls /dev/ttyUSB*` no muestra nada | En máquina virtual, marcar el FTDI en Dispositivos, USB; si no, revisar el cable |
| `Permission denied` al abrir el puerto | `sudo chmod 666 /dev/ttyUSB0` o `scripts/preparar_puerto.sh`; permanente: `sudo usermod -aG dialout $USER` y volver a entrar |
| `Incorrect status packet` / `There is no status packet!` | Latencia en 1 ms (`preparar_puerto.sh`), 12 V encendida, un solo `control_servo` (`pkill -f control_servo`), otro puerto USB o cable; el controlador ya reintenta 3 veces. Lo más estable es conectar el U2D2 directo a la máquina que corre el controlador, sin máquina virtual |
| `Package 'pincher_control' not found` | Falta `source ~/proyecto_ws/install/setup.bash` (alias `proyws`) en esa terminal |
| `/linea/e2/estado` no publica | La estación no está corriendo (terminal 2) |
| El brazo real queda vertical al ir a `HOME` del controlador y en L con `HOME` de la estación | Es lo esperado: `/pincher/home` va al centro del servo; `orden HOME` va a q = 0 |
| El robot real se mueve a saltos | El bus no sostiene el tráfico del controlador (≈ 300 transacciones por segundo), sobre todo con el USB dentro de una máquina virtual: conectar el U2D2 al computador que corre el controlador y reducir las transacciones (secciones 6.10 y 14.2) |
| Los gestos no responden | `ros2 topic echo /gestos/estado`; verificar `fuente`, luz y que la mano llene ~1/3 de la imagen; probar `enviar:=false` y el visor `http://localhost:8090` |
| El celular no conecta | `curl -sI http://IP:4747/video \| head -1`; misma red, VM en adaptador puente, app con el servidor iniciado |

---

## 16. Conclusiones y referencias

### Conclusiones

- Separar la **lógica de la estación** (sin ROS) de su **nodo** permitió probar la máquina de estados, el protocolo, la cinemática y la escena con `pytest` antes de tener Gazebo o robot: 165 pruebas.
- Definir una **interfaz única** (`/pincher/command` y `/joint_states`) hizo que el mismo código sirva para RViz, Gazebo y el robot real.
- La **cinemática inversa geométrica** (desacople de muñeca y ley de cosenos) da la solución exacta en forma cerrada, sin iterar, y permite descartar de inmediato las soluciones que salen de los límites o chocan con el propio brazo. Mover las cuatro articulaciones con la misma curva de quinto orden hace que lleguen juntas y que el arranque y el frenado sean suaves.
- El **alcance del Pincher con la pinza hacia abajo** (~16 cm) condicionó toda la celda: la geometría se decidió por el robot, no por la estética.
- Dejar que la **física** haga lo que hace el Pincher y limitar el teletransporte a lo que hace la etapa vecina mantiene la simulación honesta: si el robot suelta mal una pieza, cae mal.
- Un protocolo de transferencia con **acuses por id** y estados explícitos hace que cada falla tenga un código y una recuperación definidos (`FAULT` → `RESET`).
- Los **gestos** muestran cómo una interfaz de operador se añade como un publicador más, sin tocar la estación.
- **El movimiento a saltos del robot real se debió al bus de comunicación y a la máquina virtual.** El controlador escribe la meta de cada servo en una transacción separada (200 por segundo a 50 Hz) y lee la posición de los cinco a 20 Hz (100 por segundo): unas 300 transacciones por segundo, cada una esperando respuesta, en un solo puerto y un solo hilo. Con el adaptador USB pasado a la máquina virtual, cada transacción tarda más y el bus no alcanza; las metas se atrasan y el brazo avanza a tirones. La simulación no tiene este límite porque no depende de un bus físico. Para el robot real conviene conectar el U2D2 directamente al computador que corre el controlador y reducir las transacciones, como se describe en las mejoras de la sección 14.

### Referencias

1. LabSIR UN. *Intro Linux*. https://github.com/labsir-un/ROB_Intro_Linux
2. LabSIR UN. *Instalación de ROS 2 Lyrical en Ubuntu 26.04*. https://github.com/labsir-un/Robotica_2026-II_Instalacion_ROS2_Lyrical_Ubuntu_26.04
3. LabSIR UN. *Arquitectura de funcionamiento de ROS 2*. https://github.com/labsir-un/Robotica_2026-II_Arquitectura_Funcionamiento_ROS2_Graph
4. LabSIR UN. *PhantomX Pincher X100 con ROS 2 Lyrical*. https://github.com/labsir-un/Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical
5. LabSIR UN. *KIT Phantom X Pincher ROS 2*. https://github.com/labsir-un/KIT_Phantom_X_Pincher_ROS2
6. LabSIR UN. *3D Models KIT Phantom Pincher X100*. https://github.com/labsir-un/3DModels_KIT_Phantom_Pincher_X100
7. Trossen Robotics. *PincherX-100, especificaciones*. https://docs.trossenrobotics.com/interbotix_xsarms_docs/specifications/px100.html
8. Open Robotics. *ROS 2 Lyrical Luth Documentation*. https://docs.ros.org/en/lyrical/
9. Open Robotics. *Gazebo Sim (Jetty) y ros_gz*. https://gazebosim.org/docs
10. Google. *MediaPipe Hand Landmarker*. https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker
11. ROBOTIS. *DYNAMIXEL SDK*, e-Manual.
12. Seiko Epson. *EPSON RC+ y SPEL+, manual del lenguaje (T3-401S)*.
13. J. J. Craig, *Introduction to Robotics: Mechanics and Control*, 4.ª ed., Pearson, 2018.
