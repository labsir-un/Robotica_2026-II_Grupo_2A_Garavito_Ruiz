# Laboratorio No. 05 - Cinemática del PhantomX Pincher X100 (No. 02)

**Robótica 2026-II** · Universidad Nacional de Colombia · LabSIR

| | |
|---|---|
| Integrantes | David Felipe Ruiz Reyes, Marbel Alexandra Garavito Cordero |
| Robot | PhantomX Pincher X100 No. 02 |
| Software | Ubuntu 26.04, ROS 2 Lyrical Luth, Gazebo Jetty, Python 3, colcon |
| Repositorios base | `Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical`, `KIT_Phantom_X_Pincher_ROS2`, `3DModels_KIT_Phantom_Pincher_X100` |

## Contenido

1. [Descripción de la solución](#1-descripción-de-la-solución)
2. [Estructura del repositorio](#2-estructura-del-repositorio)
3. [Instalación y ejecución](#3-instalación-y-ejecución)
4. [Actividades](#4-actividades)
5. [Cinemática directa e inversa](#5-cinemática-directa-e-inversa)
6. [Comunicación con los servos](#6-comunicación-con-los-servos)
7. [Diagramas de flujo](#7-diagramas-de-flujo)
8. [Plano de planta](#8-plano-de-planta)
9. [Pruebas automáticas](#9-pruebas-automáticas)
10. [Video](#10-video)
11. [Conclusiones individuales](#11-conclusiones-individuales)
12. [Referencias](#12-referencias)

Hay tres orígenes de datos:

| Origen | Cómo se obtiene | Dónde |
|---|---|---|
| Simulador interno | `lab5 --sim`: sin ROS; reproduce el retardo del servo, la cuantización del encoder y un offset de cero oculto | `datos/simulacion/`, gráficas `sim_*` |
| Gazebo | `ros2 launch pincher_gazebo gazebo.launch.py` y `lab5` sin `--sim` | `datos/gazebo/` |
| Robot real | `use_hardware:=true` y `lab5` sin `--sim` | `datos/real/` y tablas *robot real* |

---

## 1. Descripción de la solución

Se agregaron al workspace de la guía 06 dos paquetes, `pincher_lab5` y `pincher_gazebo`, que no modifican `pincher_description`. `pincher_control` es el de la guía con dos cambios para el robot real (sección 3.4): la correspondencia entre el cero del servo y el del URDF, y los reintentos en el bus. `pincher_lab5` publica en `/pincher/command` (`sensor_msgs/JointState`, radianes) y lee `/joint_states`, de modo que funciona igual con el robot real (`use_hardware:=true`), con el controlador sin hardware (`use_hardware:=false`) y con Gazebo. `pincher_gazebo` simula el robot con la misma interfaz: el cambio de simulación a robot real consiste en lanzar otro `launch` y no toca el código de la práctica.

![Arquitectura](docs/img/arquitectura_ros.png)

Cada actividad es un subcomando de una sola herramienta, `lab5`. Todas las trayectorias pasan por la misma rutina de ejecución, que antes de mover el robot comprueba:

- que cada articulación esté dentro de `config/limites.yaml`,
- que codo, muñeca y TCP no bajen de la altura mínima (`z_min_m`),
- que el brazo no se choque consigo mismo (herramienta contra brazo superior, y antebrazo o herramienta contra la columna de la base; separación mínima 30 mm entre ejes, 45 mm con la base),
- que ninguna velocidad supere el máximo de la articulación.

Si una verificación falla no se envía ningún comando. `Ctrl+C` detiene la ejecución y deja el brazo en su posición actual. Ni un bloqueo de seguridad ni `Ctrl+C` mandan el brazo a HOME por su cuenta; para volver se usa `lab5 home`.

| Módulo | Contenido |
|---|---|
| `kinematics.py` | DH, cinemática directa e inversa (codo arriba y abajo) |
| `trajectories.py` | interpolación lineal, cúbica y quíntica, secuencial, senoidal, métricas de suavidad |
| `limits.py` | límites, verificación de poses y trayectorias, offsets de cero |
| `runner.py` | ejecución con registro, acercamiento, parada con `Ctrl+C`, errores |
| `activities.py` | actividades 2 a 15 |
| `figures.py` | trazos de triángulo, cuadrado, círculo y letras; planeación cartesiana |
| `choreo.py` | coreografía por pulsos y sincronización con el tempo |
| `clients.py` | cliente ROS 2 y cliente simulado con la misma interfaz |
| `plots.py` | gráficas |

Nodos y launch de `pincher_gazebo`:

| Elemento | Función |
|---|---|
| `gz_command_bridge` | Recibe `/pincher/command` y publica un `Float64` por articulación hacia Gazebo; mueve los dos dedos a partir de `gripper`; ofrece `/pincher/home`, `/pincher/software_stop` y `/pincher/torque_enable` como el controlador real |
| `escena_gz` | Solo con `escena:=true` (proyecto): sujeta y suelta piezas del mundo con `DetachableJoint` y las reparte según el lote; el laboratorio 5 no lo usa |
| `gazebo.launch.py` | Gazebo con la mesa, el robot (`pincher_gz.urdf.xacro`), `ros_gz_bridge` (`/clock`, `/joint_states`, comandos), `robot_state_publisher` y RViz |
| `bringup.launch.py` | Un solo comando para `modo:=gazebo`, `modo:=rviz` o `modo:=real` |
| `pincher_gz.urdf.xacro` | El xacro de la guía con inercias, amortiguamiento y los controladores de posición de Gazebo; la geometría no cambia |

## 2. Estructura del repositorio

```text
Lab5_PhantomX_Pincher_No2/
├── README.md
├── ros2_ws/src/
│   ├── pincher_control/        guía 06, con offsets del cero y reintentos del bus (3.4)
│   ├── pincher_description/    guía 06, con las 8 mallas STL
│   ├── pincher_gazebo/         simulación en Gazebo con la interfaz del robot real
│   │   ├── pincher_gazebo/     gz_command_bridge.py, mapeo.py, escena.py, escena_gz.py, mundo.py
│   │   ├── launch/             gazebo.launch.py, bringup.launch.py
│   │   ├── urdf/ worlds/       pincher_gz.urdf.xacro, pincher_world.sdf, escena.sdf
│   │   └── test/
│   └── pincher_lab5/           este laboratorio
│       ├── pincher_lab5/       código
│       ├── config/             limites.yaml, calibracion.yaml, poses_teach.yaml
│       └── test/               pruebas automáticas
├── docs/
│   ├── img/                    diagramas, plano de planta, figuras
│   └── src/                    fuentes .dot de los diagramas de flujo
├── datos/
│   ├── real/                   mediciones del robot real
│   ├── gazebo/                 resultados con Gazebo
│   └── simulacion/             CSV y gráficas del simulador interno (--sim)
├── media/                      videos
└── scripts/                    crear_workspace.sh, preparar_puerto.sh, rutina_real.sh, generar_docs.py, medidas_stl.py
```

Las carpetas `build/`, `install/` y `log/` no se suben (`.gitignore`).

## 3. Instalación y ejecución

Cada terminal es una ventana distinta de Ubuntu; en las instrucciones se indica en cuál va cada comando.

### 3.1 Dependencias

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep python3-tk python3-serial \
  python3-numpy python3-yaml python3-matplotlib python3-pytest \
  ros-lyrical-dynamixel-sdk ros-lyrical-xacro ros-lyrical-robot-state-publisher \
  ros-lyrical-joint-state-publisher ros-lyrical-rviz2 ros-lyrical-tf2-tools \
  ros-lyrical-ros-gz
sudo usermod -aG dialout $USER      # solo para el robot real; cerrar sesión y volver a entrar
```

`ros-lyrical-ros-gz` instala Gazebo Jetty, la versión que acompaña a Lyrical.

### 3.2 Workspace `lab5_ws`

```bash
git clone <URL_DEL_REPOSITORIO> ~/Lab5_PhantomX_Pincher_No2
~/Lab5_PhantomX_Pincher_No2/scripts/crear_workspace.sh        # crea ~/lab5_ws, instala dependencias y compila
```

El script enlaza los paquetes de `ros2_ws/src` en `~/lab5_ws/src`, ejecuta `rosdep` y `colcon build --symlink-install`. Equivale a:

```bash
mkdir -p ~/lab5_ws/src && cd ~/lab5_ws
ln -s ~/Lab5_PhantomX_Pincher_No2/ros2_ws/src/* src/
source /opt/ros/lyrical/setup.bash
rosdep install -y -r -i --from-paths src --rosdistro lyrical
colcon build --symlink-install
```

En cada terminal nueva:

```bash
source /opt/ros/lyrical/setup.bash && source ~/lab5_ws/install/setup.bash
```

### 3.3 Simulación en Gazebo

Terminal 1:

```bash
ros2 launch pincher_gazebo gazebo.launch.py
```

Abre Gazebo con el robot sobre la mesa y RViz. Opciones: `gui:=false` (Gazebo sin ventana), `rviz:=false`, `use_meshes:=false` (cajas en lugar de mallas) y `gz_extra:="--render-engine ogre"` en máquinas virtuales sin aceleración 3D.

Terminal 2 (desde la raíz del repositorio, `cd ~/Lab5_PhantomX_Pincher_No2`):

```bash
ros2 run pincher_lab5 lab5 --salida datos/gazebo --si estado
ros2 run pincher_lab5 lab5 --salida datos/gazebo --si articulacion codo --angulos=-30,0,30,45
```

`lab5` pide confirmación antes de mover; `--si` la omite. Los resultados se guardan en la carpeta de `--salida`, relativa al directorio donde se ejecuta el comando.

El mundo de este laboratorio es solo la mesa y el robot. La mesa con cunas y piezas del proyecto se activa con `escena:=true` y no se usa aquí.

Para ver el modelo sin física: `ros2 launch pincher_gazebo bringup.launch.py modo:=rviz`.

### 3.4 Robot real

El robot real usa la misma interfaz; solo cambia el `launch`. `pincher_system.launch.py` no carga `config/ax12a.yaml` ni `xl430.yaml`, así que `dxl_ids`, `joint_signs`, `home_positions` y `torque_limit` salen de los valores por defecto de `control_servo.py`; para usar un YAML hay que lanzar el nodo con `--ros-args --params-file`.

Terminal 1:

```bash
ros2 launch pincher_gazebo bringup.launch.py modo:=real motor_model:=ax12a port:=/dev/ttyUSB0
```

o, directamente con el paquete de la guía:

```bash
ros2 launch pincher_control pincher_system.launch.py \
  motor_model:=ax12a use_hardware:=true port:=/dev/ttyUSB0 use_meshes:=true start_gui:=false
```

Terminal 2 (desde la raíz del repositorio; `--motor` debe coincidir con el modelo de servo):

```bash
ros2 run pincher_lab5 lab5 --motor ax12a --salida datos/real estado
```

Parada de software: `ros2 run pincher_lab5 lab5 stop`. La parada de emergencia real es desconectar la fuente de 12 V.

#### Puerto USB

Con el U2D2 conectado:

```bash
~/Lab5_PhantomX_Pincher_No2/scripts/preparar_puerto.sh /dev/ttyUSB0
```

El script da permisos al puerto, fija el temporizador de latencia del FTDI en 1 ms y avisa si ya hay un `control_servo` abierto. Equivale a:

```bash
sudo chmod 666 /dev/ttyUSB0
echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
pgrep -af control_servo
```

Los servos se buscan con `ros2 run pincher_control scan_dynamixel --ros-args -p protocol_version:=1.0 -p max_id:=10`; deben aparecer los IDs 1 a 5. En una máquina virtual el adaptador se pasa al invitado desde el menú de VirtualBox (Dispositivos, USB, FTDI).

#### Correspondencia entre el cero del servo y el URDF

Con los AX-12A en su centro (512) el brazo queda recto hacia arriba. En el URDF, $q = 0$ es una L: brazo superior a 72,7° sobre la horizontal y antebrazo horizontal (TCP en 251,5, 0, 190,5 mm). Para que la misma orden produzca la misma pose en Gazebo y en el robot real, `control_servo.py` suma a cada articulación un desfase `joint_offsets_rad`, que es el ángulo del URDF correspondiente al servo centrado:

$$q_{URDF} = signo \cdot q_{servo} + offset, \qquad q_{servo} = (q_{URDF} - offset)/signo$$

| Articulación | Offset AX-12A (rad) | Offset (°) |
|---|---|---|
| waist | 0 | 0 |
| shoulder | −0,3023 | −17,32 |
| elbow | −1,2685 | −72,68 |
| wrist | 0 | 0 |
| gripper | 0 | 0 |

Consecuencias:

- `lab5 articulacion ...` y `lab5 estado` trabajan en el marco del URDF, igual que en Gazebo. Con $q = 0$ los servos del hombro y del codo quedan en 453 y 264.
- `lab5 home` llama al servicio `/pincher/home`, que lleva los servos al centro: el brazo queda vertical, con $q = (0, -17{,}3°, -72{,}7°, 0, 0)$ y el TCP a 415 mm sobre la base. Las actividades parten y terminan en la pose segura, $q = 0$ (la L).
- Los XL430 no tienen offsets (el perfil `xl430` los deja vacíos). Se pueden fijar con `-p joint_offsets_rad:="[...]"` (cinco valores).
- El offset de `calibracion.yaml` (actividad 5) se aplica además de este.

#### Reintentos en el bus

Con el USB de una máquina virtual aparecieron lecturas fallidas (`Incorrect status packet`, `There is no status packet!`), incluso en el arranque al habilitar el torque. `control_servo.py` limpia el puerto al abrirlo (`clearPort` y 0,15 s de espera) y reintenta hasta tres veces cada lectura y cada escritura, limpiando el puerto entre intentos. Si los tres intentos fallan se informa el error como antes. Lo más fiable sigue siendo conectar el U2D2 directamente a la máquina que corre el controlador, sin máquina virtual.

#### Qué se comprobó con el robot real

Se comprobó la detección de los cinco servos (IDs 1 a 5, AX-12A), el movimiento con la interfaz gráfica de `pincher_control` y la pose L al ordenar $q = 0$ después de aplicar los offsets. Las actividades 2 a 15 con el robot real se ejecutan y se registran en `datos/real`.

#### Rutina completa

Para recorrer las actividades con el robot real, con HOME y una pausa entre una y otra:

```bash
~/Lab5_PhantomX_Pincher_No2/scripts/rutina_real.sh        # pausa de 5 s
~/Lab5_PhantomX_Pincher_No2/scripts/rutina_real.sh 10     # pausa de 10 s
```

Usa `--si` (sin confirmación por movimiento), así que el controlador debe estar corriendo, el brazo con espacio libre y la mano cerca del interruptor de la fuente. No incluye `calib` ni `teach`. `Ctrl+C` detiene toda la rutina.

#### Fallas frecuentes

| Síntoma | Causa y acción |
|---|---|
| `ls /dev/ttyUSB*` no muestra nada | En máquina virtual, marcar el FTDI en Dispositivos, USB; en otro caso revisar el cable |
| `Permission denied` al abrir el puerto | `sudo chmod 666 /dev/ttyUSB0` (permanente: `sudo usermod -aG dialout $USER` y volver a entrar) |
| `Incorrect status packet` o `There is no status packet!` | Temporizador de latencia en 1, fuente de 12 V encendida, un solo `control_servo` (`pkill -f control_servo`), otro puerto USB o cable |
| `Package 'pincher_control' not found` | Falta `source ~/lab5_ws/install/setup.bash` en esa terminal |
| El brazo del robot real no coincide con RViz | Comprobar que el controlador es el de este repositorio (con `joint_offsets_rad`) y que se recompiló o se usa `--symlink-install` |

### 3.5 Sin ROS

Cualquier actividad se puede probar con el simulador interno:

```bash
cd ros2_ws/src/pincher_lab5
python3 -m pincher_lab5.cli --sim --salida /tmp/prueba senoidal codo
```

## 4. Actividades

### Actividad 1. Preparación

Instalar ROS 2 Lyrical Luth en Ubuntu 26.04 según la guía 02, crear el workspace según la guía 06 y compilar `pincher_control`, `pincher_description` y `pincher_lab5` (sección 3). Se comprueba con `ros2 pkg prefix pincher_lab5` y con `/joint_states` activo.

### Actividad 2. Identificación de articulaciones

Comando: `lab5 identificacion`. Los IDs y el sentido positivo son los del controlador y del URDF; la columna de la pinza debe confirmarse en el robot.

| Articulación | ID | Referencia | Sentido positivo | Función |
|---|---|---|---|---|
| Base (waist) | 1 | centro del servo (512 en AX-12A, 2048 en XL430) | antihorario visto desde arriba (+z) | Gira todo el brazo alrededor del eje vertical |
| Hombro (shoulder) | 2 | centro del servo | el brazo baja hacia adelante | Levanta o baja el brazo superior |
| Codo (elbow) | 3 | centro del servo | el antebrazo baja | Extiende o recoge el antebrazo |
| Muñeca (wrist) | 4 | centro del servo | la herramienta baja | Inclina la pinza (cabeceo) |
| Pinza (gripper) | 5 | centro del servo | *robot real: abre / cierra* | Abre y cierra los dedos |

### Actividad 3. Medición de dimensiones

![Dimensiones](docs/img/dimensiones_px100.png)

Dimensiones cinemáticas del modelo `robot.xacro`:

| Dimensión | Valor |
|---|---|
| Altura del eje del hombro sobre la base, d1 | 89.45 mm |
| Brazo superior, L2 (desplazamiento 31.5 mm, componente vertical 101 mm) | 105.8 mm |
| Antebrazo, L3 | 101 mm |
| Muñeca al TCP, L4 | 119 mm |
| Alcance horizontal máximo del TCP | 326 mm |

Cajas envolventes de las mallas STL (`scripts/medidas_stl.py`):

| Malla | X (mm) | Y (mm) | Z (mm) |
|---|---|---|---|
| px100_1_base.stl | 120.0 | 189.8 | 52.6 |
| px100_2_shoulder.stl | 42.4 | 42.3 | 55.7 |
| px100_3_upper_arm.stl | 44.0 | 57.2 | 116.7 |
| px100_4_forearm.stl | 44.0 | 114.2 | 28.5 |
| px100_5_gripper.stl | 44.0 | 66.4 | 46.7 |
| px100_6_gripper_prop.stl | 20.5 | 5.0 | 36.5 |
| px100_7_gripper_bar.stl | 103.5 | 28.0 | 49.2 |
| px100_8_gripper_finger.stl | 55.3 | 16.0 | 29.0 |

Medición con calibrador sobre el robot real:

| Dimensión | Modelo (mm) | Calibrador (mm) |
|---|---|---|
| Altura de la base al eje del hombro | 89.45 | |
| Distancia hombro - codo | 105.8 | |
| Distancia codo - muñeca | 101 | |
| Última articulación - TCP | 119 | |
| Apertura máxima de la pinza | | |
| Ancho de los dedos | | |

### Actividad 4. Movimiento individual

Comando: `lab5 articulacion codo --angulos=-30,0,30,45`. Se envía cada ángulo con interpolación quíntica, se mantiene 1.2 s, se lee la posición y al final se regresa a la posición de referencia. Siempre se piden al menos 3 posiciones.

![A4](docs/img/sim_a4_codo.png)

Simulación, codo:

| q deseado (°) | q medido (°) | error (°) |
|---|---|---|
| -30.0 | -29.91 | -0.09 |
| 0.0 | 0.00 | 0.00 |
| 30.0 | 29.91 | 0.09 |
| 45.0 | 44.87 | 0.13 |

Robot real: repetir para las cinco articulaciones y registrar en `datos/real/a4_*.csv`.

### Actividad 5. Calibración de cero y error articular

Comando: `lab5 calib todas --manual --guardar`. Para cada articulación se recorren 5 posiciones (±54° por defecto) con las demás articulaciones en una pose de apoyo que mantiene todo el brazo sobre la mesa. En cada posición se compara el ángulo deseado con el medido (con `--manual` se digita el valor leído en un transportador o inclinómetro; sin él se usa el encoder del servo):

$$e_q = q_{deseado} - q_{medido}$$

Se reportan error máximo, error medio absoluto y el offset de cero, que es el promedio de $e_q$. Con `--guardar` el offset se escribe en `config/calibracion.yaml` y a partir de ahí toda orden se envía como $q_{comando} = q_{deseado} + offset$. Este offset es adicional al del controlador descrito en la sección 3.4.

![A5](docs/img/sim_a5_calibracion_hombro.png)

Simulación (offset oculto del simulador entre paréntesis):

| Articulación | Error máx (°) | Error medio abs (°) | Offset de cero (°) |
|---|---|---|---|
| Base (+1.2) | 1.20 | 1.20 | -1.20 |
| Hombro (-0.8) | 0.80 | 0.80 | 0.80 |
| Codo (+1.5) | 1.50 | 1.50 | -1.50 |
| Muñeca (-2.0) | 2.00 | 2.00 | 2.00 |

Robot real:

| Articulación | Error máx (°) | Error medio abs (°) | Offset de cero (°) |
|---|---|---|---|
| Base | | | |
| Hombro | | | |
| Codo | | | |
| Muñeca | | | |

### Actividad 6. Límites seguros

Los límites están en `config/limites.yaml` y se verifican en cada trayectoria (límites articulares, altura mínima y velocidad). Los valores de `limites.yaml` son conservadores respecto al rango de los servos: cintura ±120°, hombro, codo y muñeca ±100°, pinza ±60°.

La autocolisión se calcula con la cinemática (`kinematics.autocolision`) y no con el simulador: el xacro original no trae geometría de colisión y Gazebo no la detecta. Los 30 mm y 45 mm son distancias mínimas entre los ejes de los eslabones.

| Articulación | Inferior (°) | Superior (°) | Margen respecto al límite del servo |
|---|---|---|---|
| Base | -120 | 120 | |
| Hombro | -100 | 100 | |
| Codo | -100 | 100 | |
| Muñeca | -100 | 100 | |
| Pinza | -60 | 60 | |

Altura mínima de codo, muñeca y TCP: 15 mm. Velocidad máxima: 1.0 rad/s (base, muñeca, pinza) y 0.8 rad/s (hombro, codo). Un comando fuera de estos límites se bloquea con el mensaje `BLOQUEADO POR SEGURIDAD`. Si el robot ya está por debajo de esa altura al empezar (por ejemplo, vencido por la gravedad en Gazebo), las trayectorias que parten de la pose medida pueden subirlo siempre que ningún punto quede más bajo que el de partida y la meta sea segura; `lab5 home` también lo devuelve a la pose cero.

![Espacio de trabajo](docs/img/espacio_trabajo.png)

### Actividad 7. Movimiento simultáneo por configuraciones

Comando: `lab5 configs` (`--solo-validar` revisa sin mover, `--ajustar` recorta a los límites). Se parte de la pose segura, se pasa por las cinco configuraciones con las cinco articulaciones al mismo tiempo (quíntica) y se regresa.

| # | q (°) base, hombro, codo, muñeca, pinza | TCP x, y, z (mm) | Estado |
|---|---|---|---|
| 1 | 0, 0, 0, 0, 0 | 251.5, 0.0, 190.5 | segura |
| 2 | 25, 25, 20, -20, 0 | 227.0, 105.9, 46.0 | segura |
| 3 | -35, 35, -30, 30, 0 | 230.9, -161.7, 77.1 | segura |
| 4 | 85, -20, 55, 25, 0 | 12.0, 136.8, 34.1 | segura |
| 5 | 80, -35, 55, -45, 0 | 29.6, 168.0, 206.0 | segura |

Con los límites de `limites.yaml` ninguna configuración se modifica: en todas, codo, muñeca y TCP quedan por encima de 15 mm (el TCP más bajo es el de la configuración 4, a 34.1 mm).

![A7](docs/img/sim_a7_configuraciones.png)

### Actividad 8. Movimiento secuencial vs simultáneo

Comando: `lab5 secuencial` (de la configuración 1 a la 4). El orden secuencial es base, hombro, codo, muñeca y pinza, con la misma velocidad pico en ambos modos.

![A8](docs/img/sim_a8_trayectoria_tcp.png)

Simulación:

| Modo | Tiempo (s) | Recorrido del TCP (mm) | Aceleración RMS (rad/s²) | Jerk RMS (rad/s³) |
|---|---|---|---|---|
| Simultáneo | 6.95 | 419 | 1.91 | 86.8 |
| Secuencial | 15.14 | 731 | 0.97 | 46.1 |

El movimiento simultáneo tarda menos de la mitad y recorre una trayectoria más corta del TCP; el secuencial es más suave porque cada articulación se mueve sola, pero el brazo se detiene entre un movimiento y el siguiente.

### Actividad 9. Interpolación

Comando: `lab5 interpolacion`. Se mueve entre dos poses en 3 s con tres perfiles: lineal, cúbica $s = 3\tau^2 - 2\tau^3$ y quíntica $s = 10\tau^3 - 15\tau^4 + 6\tau^5$.

![A9](docs/img/sim_a9_perfiles.png)

| Perfil | Velocidad pico (rad/s) | Aceleración RMS (rad/s²) | Jerk RMS (rad/s³) | Error máx (°) |
|---|---|---|---|---|
| Lineal | 0.23 | 0.00 | 0.0 | 1.08 |
| Cúbica | 0.35 | 0.18 | 0.7 | 1.52 |
| Quíntica | 0.44 | 0.21 | 0.4 | 1.88 |

La lineal tiene velocidad constante pero salta de 0 a la velocidad final en el primer instante. La cúbica arranca y termina con velocidad cero. La quíntica además tiene aceleración cero en los extremos y menor jerk que la cúbica. A mayor velocidad pico, mayor error de seguimiento (última columna).

### Actividad 10. Seguimiento senoidal

Comando: `lab5 senoidal codo`. Se aplica $q(t) = q_0 + A\sin(2\pi f t)$ durante 3 ciclos, con $A \in \{10°, 20°\}$ y $f \in \{0.1, 0.25\}$ Hz (4 pruebas).

![A10](docs/img/sim_a10_codo_A20_f025.png)

| A (°) | f (Hz) | Error máx (°) | RMSE (°) |
|---|---|---|---|
| 10 | 0.10 | 0.57 | 0.32 |
| 10 | 0.25 | 1.23 | 0.77 |
| 20 | 0.10 | 1.03 | 0.63 |
| 20 | 0.25 | 2.33 | 1.54 |

El error crece con la amplitud y con la frecuencia, porque la velocidad pedida es $A\cdot 2\pi f$ y el servo responde con retardo.

Robot real:

| A (°) | f (Hz) | Error máx (°) | RMSE (°) |
|---|---|---|---|
| 10 | 0.10 | | |
| 10 | 0.25 | | |
| 20 | 0.10 | | |
| 20 | 0.25 | | |

### Actividad 11. Cinemática directa

Comando: `lab5 fk` (las cinco configuraciones) o `lab5 fk --q 25,25,20,-20`. Con valores negativos al inicio se escribe `--q=-35,35,-30,30` (con el signo igual). El desarrollo está en la sección 5.

| # | q1..q4 (°) | x (mm) | y (mm) | z (mm) | roll (°) | pitch (°) | yaw (°) |
|---|---|---|---|---|---|---|---|
| 1 | 0, 0, 0, 0 | 251.5 | 0.0 | 190.5 | 0.0 | 0.0 | 0.0 |
| 2 | 25, 25, 20, -20 | 227.0 | 105.9 | 46.0 | 0.0 | 25.0 | 25.0 |
| 3 | -35, 35, -30, 30 | 230.9 | -161.7 | 77.1 | 0.0 | 35.0 | -35.0 |
| 4 | 85, -20, 55, 25 | 12.0 | 136.8 | 34.1 | 0.0 | 60.0 | 85.0 |
| 5 | 80, -35, 55, -45 | 29.6 | 168.0 | 206.0 | 0.0 | -25.0 | 80.0 |

Estos valores coinciden con la composición de las transformaciones del `robot.xacro` (diferencia máxima de $10^{-16}$ m en 2000 poses aleatorias). Para compararlos con RViz se lanza el sistema, se envía cada configuración con `lab5 configs` y se lee la transformación del TCP:

```bash
ros2 run tf2_ros tf2_echo link0 gripper_bar
```

Comparación con RViz (robot real o sin hardware):

| # | x (mm) RViz | y (mm) RViz | z (mm) RViz | Diferencia (mm) |
|---|---|---|---|---|
| 1 | | | | |
| 2 | | | | |
| 3 | | | | |
| 4 | | | | |
| 5 | | | | |

### Actividad 12. Cinemática inversa

Comando: `lab5 ik --ejecutar` o con puntos propios: `lab5 ik --punto 150,0,80,45 --punto 180,60,100,30 --codo up --ejecutar` (x, y, z en mm y θ en grados; θ > 0 apunta la herramienta hacia abajo). Para cada punto se calculan las dos soluciones (codo arriba y codo abajo), se descartan las que salen de los límites, se informa si el punto es inalcanzable y, con `--ejecutar`, se mueve el robot a la solución válida más cercana a la pose actual.

![IK](docs/img/ik_codo_arriba_abajo.png)

| # | Objetivo (mm), θ | Codo | q1..q4 (°) | Estado |
|---|---|---|---|---|
| 1 | (150, 0, 80), 45° | arriba | 0.00, -34.74, 49.81, 29.94 | válida |
| 1 | (150, 0, 80), 45° | abajo | 0.00, 82.90, 164.84, 157.26 | descartada: codo y muñeca fuera de límites |
| 2 | (180, 60, 100), 30° | arriba | 18.43, -21.60, 42.15, 9.45 | válida |
| 2 | (180, 60, 100), 30° | abajo | 18.43, 89.07, 172.49, 128.44 | descartada |
| 3 | (120, -80, 60), 60° | arriba | -33.69, -23.40, 41.63, 41.77 | válida |
| 3 | (120, -80, 60), 60° | abajo | -33.69, 86.79, 173.01, 160.20 | descartada |
| 4 | (100, 100, 120), 20° | arriba | 45.00, -59.59, 63.59, 16.00 | válida |
| 4 | (100, 100, 120), 20° | abajo | 45.00, 70.06, 151.06, 158.88 | descartada |
| 5 | (200, -40, 150), 0° | arriba | -11.31, -20.25, 46.78, -26.53 | válida |
| 5 | (200, -40, 150), 0° | abajo | -11.31, 94.65, 167.87, 97.48 | descartada |
| 6 | (350, 0, 100), 0° | - | - | inalcanzable (supera el alcance de 326 mm) |

Con los límites actuales la solución de codo abajo queda siempre fuera de rango; si el robot real admite ±150°, algunas pasan a ser válidas y se pueden comparar.

Robot real (posición alcanzada, calculada con FK de lo medido):

| # | Objetivo (mm) | Alcanzado (mm) | Error (mm) |
|---|---|---|---|
| 1 | 150, 0, 80 | | |
| 2 | 180, 60, 100 | | |
| 3 | 120, -80, 60 | | |
| 4 | 100, 100, 120 | | |
| 5 | 200, -40, 150 | | |

### Actividad 13. Teach and repeat

Dos comandos y un archivo YAML (`config/poses_teach.yaml`):

- `lab5 teach --n 8`: deshabilita el torque, el usuario mueve el brazo a mano y guarda cada pose con nombre y tiempo de transición. Al terminar baja la velocidad del servo, habilita el torque y envía la posición actual para que el brazo no salte a la meta anterior.
- `lab5 play [--bucle] [--escala-tiempo 1.5]`: lee el YAML, valida cada pose contra los límites, va a la primera pose y recorre las demás en orden con trayectoria quíntica. El tiempo de transición se edita en el YAML (`t_s`) o con `--escala-tiempo`. `Ctrl+C` detiene la reproducción y mantiene la posición.

```yaml
poses:
  - {nombre: inicio,    t_s: 2.0, q_deg: [0, 0, 0, 0, 0]}
  - {nombre: elevar,    t_s: 2.0, q_deg: [0, -30, 10, 10, 0]}
  - {nombre: izquierda, t_s: 2.5, q_deg: [40, -10, 30, -20, 0]}
  ...
```

El archivo incluido trae 8 poses de ejemplo, todas verificadas contra los límites; se sobrescribe con las poses enseñadas en el robot.

![Teach and repeat](docs/img/flujo_teach_repeat.png)

### Actividad 14. Dibujo de figuras

Comando: `lab5 figura triangulo|cuadrado|circulo|iniciales [--texto DM] [--tamano 0.05]`. Los trazos se subdividen en pasos de 2 mm, cada punto se resuelve con la cinemática inversa (herramienta inclinada 70° respecto a la horizontal, codo arriba) y entre trazos se levanta la herramienta. Con `--solo-planear` solo se calcula y se grafica. Antes de ejecutar, el trazo se publica en `/lab5/trazo` (`nav_msgs/Path`) para verlo en RViz sin necesidad de marcador.

Parámetros por defecto: centro en x = 160 mm, y = 0; tamaño 50 mm; altura del TCP al dibujar 50 mm y al levantar 80 mm. Con un marcador real se ajusta `--z-trazo` a la altura del TCP cuando la punta toca el papel.

| Figura | Puntos | Duración (s) |
|---|---|---|
| Triángulo | 526 | 10.5 |
| Cuadrado | 651 | 13.0 |
| Círculo | 544 | 10.9 |
| Iniciales "DM" | 1106 | 22.1 |

![Triángulo](docs/img/sim_a14_triangulo.png) ![Cuadrado](docs/img/sim_a14_cuadrado.png)
![Círculo](docs/img/sim_a14_circulo.png) ![Iniciales](docs/img/sim_a14_iniciales.png)

Las letras disponibles son D, M, R, G, F y C (`--texto`).

![Flujo de figuras](docs/img/flujo_figura.png)

### Actividad 15. Coreografía

Comando: `lab5 dance --bpm 90 --audio cancion.mp3`. La coreografía está escrita en pulsos y no en segundos: al indicar el tempo de la canción (BPM) cada pulso dura $60/BPM$ segundos y los movimientos quedan sincronizados con la música. Tiene intro, sección de cintura, sección de ola con la pinza, sección de giros y cierre; se repiten secciones hasta superar 45 s. Empieza y termina en la pose segura, mueve las cinco articulaciones y se ejecuta de principio a fin sin intervención: cuenta atrás de 3 s, inicia el audio (si hay `mpv` o `ffplay`) y la trayectoria al mismo tiempo.

A 90 BPM dura 52.0 s y los rangos recorridos son: base 102°, hombro 36°, codo 37°, muñeca 30° y pinza 44°. Con los límites de velocidad actuales el tempo máximo directo es de unos 90 BPM; para canciones más rápidas se usa `--medio-tiempo`, que dura el doble por movimiento. El programa se niega a ejecutar si la coreografía excede los límites.

El tempo y el audio se indican al ejecutar (`--bpm`, `--audio`). Canciones propuestas por el laboratorio: `youtube.com/watch?v=a-utnfedCDE` y `youtube.com/watch?v=OCZIzzQpJUw`.

![Coreografía](docs/img/sim_a15_coreografia.png)

## 5. Cinemática directa e inversa

### Parámetros de Denavit-Hartenberg

Con $d_1 = 89.45$ mm, $L_2 = \sqrt{31.5^2 + 101^2} = 105.8$ mm, $L_3 = 101$ mm, $L_4 = 119$ mm y $\beta = \operatorname{atan2}(101, 31.5) = 72.68°$ (inclinación del brazo superior cuando $q_2 = 0$). Convención DH clásica:

| i | $\theta_i$ | $d_i$ (mm) | $a_i$ (mm) | $\alpha_i$ |
|---|---|---|---|---|
| 1 | $q_1$ | 89.45 | 0 | -90° |
| 2 | $q_2 - \beta$ | 0 | 105.8 | 0 |
| 3 | $q_3 + \beta$ | 0 | 101 | 0 |
| 4 | $q_4$ | 0 | 119 | 0 |

Cada transformación es

$$ {}^{i-1}T_i = \begin{bmatrix} c\theta_i & -s\theta_i c\alpha_i & s\theta_i s\alpha_i & a_i c\theta_i \\ s\theta_i & c\theta_i c\alpha_i & -c\theta_i s\alpha_i & a_i s\theta_i \\ 0 & s\alpha_i & c\alpha_i & d_i \\ 0 & 0 & 0 & 1 \end{bmatrix}, \qquad {}^0T_4 = {}^0T_1\,{}^1T_2\,{}^2T_3\,{}^3T_4 $$

La posición del TCP es la columna 4 de ${}^0T_4$. Como las articulaciones 2, 3 y 4 son paralelas, la orientación queda determinada por la cintura y la suma de las tres últimas: roll = 0, pitch = $q_2 + q_3 + q_4$, yaw = $q_1$.

En el plano vertical que contiene al brazo ($r = \sqrt{x^2 + y^2}$):

$$ r = L_2\cos(\beta - q_2) + L_3\cos(q_2 + q_3) + L_4\cos(q_2 + q_3 + q_4) $$

$$ z = d_1 + L_2\sin(\beta - q_2) - L_3\sin(q_2 + q_3) - L_4\sin(q_2 + q_3 + q_4) $$

### Cinemática inversa

Entrada: $(x, y, z, \phi)$, con $\phi = q_2 + q_3 + q_4$ la inclinación de la herramienta.

1. Cintura: $q_1 = \operatorname{atan2}(y, x)$ y $r = \sqrt{x^2 + y^2}$.
2. Centro de la muñeca: $w_r = r - L_4\cos\phi$, $w_z = z + L_4\sin\phi$ y $d = \sqrt{w_r^2 + (w_z - d_1)^2}$. Si $d > L_2 + L_3$ o $d < |L_2 - L_3|$ el punto es inalcanzable.
3. Ángulo del brazo superior: $\gamma = \operatorname{atan2}(w_z - d_1, w_r)$ y $\delta = \arccos\dfrac{L_2^2 + d^2 - L_3^2}{2 L_2 d}$; $\theta_2 = \gamma + \delta$ (codo arriba) o $\gamma - \delta$ (codo abajo).
4. Codo: $E = (L_2\cos\theta_2,\; d_1 + L_2\sin\theta_2)$ y $\theta_3 = \operatorname{atan2}(w_z - E_z,\; w_r - E_r)$.
5. Articulaciones: $q_2 = \beta - \theta_2$, $q_3 = -\theta_3 - q_2$, $q_4 = \phi - q_2 - q_3$.

Verificación: con 3000 poses aleatorias se calculó la FK, se resolvió la IK (5328 soluciones entre codo arriba y abajo) y se volvió a calcular la FK; la diferencia de posición y de inclinación fue menor que $10^{-9}$ en todos los casos. La prueba automática `test_ik_ida_y_vuelta` repite el ciclo con 500 poses.

### Qué ocurre después de calcular la cinemática

La cinemática directa e inversa solo entregan ángulos o posiciones para una pose. Lo que mueve el robot es la secuencia de poses en el tiempo, y esa secuencia se construye y se ejecuta así (`trajectories.py`, `limits.py` y `runner.py`):

1. **Meta.** Las actividades de movimiento articular (4, 7, 8, 9, 10) parten de ángulos dados. Las cartesianas (12 y 14) parten de un punto $(x, y, z)$ con la inclinación $\phi$ de la herramienta y se convierten a ángulos con la cinemática inversa; se escoge codo arriba o codo abajo. Las figuras usan codo arriba y la herramienta inclinada 70°.
2. **Perfil en el tiempo.** Entre la pose actual $q_0$ y la meta $q_1$ se calcula $q(t) = q_0 + s(\tau)\,(q_1 - q_0)$ con $\tau = t/T$ y $s$ lineal, cúbica ($3\tau^2 - 2\tau^3$) o quíntica ($10\tau^3 - 15\tau^4 + 6\tau^5$). La duración $T$ es la mínima que no supera la velocidad máxima de la articulación que más se mueve: $T = \max\!\left(T_{min},\; k\,\Delta q_{max} / v_{max}\right)$, con $k$ = 1 (lineal), 1,5 (cúbica) o 1,875 (quíntica), el pico de velocidad de cada perfil respecto a la velocidad media.
3. **Simultáneo o secuencial.** Con `interpolate` las cinco articulaciones se mueven **al mismo tiempo** con la misma curva $s(\tau)$: arrancan y llegan juntas y la duración la fija la articulación que más recorre. Con `sequential` se mueve **una articulación a la vez**, en el orden cintura, hombro, codo, muñeca y pinza, y cada tramo tiene su propia duración; el tiempo total es la suma de los tramos. La actividad 8 compara los dos modos con las mismas poses.
4. **Trazos cartesianos.** En las figuras la línea del trazo se divide en pasos de 2 mm y cada punto se resuelve con la cinemática inversa, de modo que el TCP sigue la línea aunque cada articulación describa su propia curva. Entre trazos la herramienta se levanta.
5. **Muestreo.** La trayectoria se entrega como una tabla de $N$ filas (una por muestra, a 50 Hz) con los ángulos de las cinco articulaciones.
6. **Verificación antes de mover.** `check_trajectory` revisa **todas** las muestras: límites articulares de `limites.yaml` (cintura ±120°, hombro, codo y muñeca ±100°, pinza ±60°), altura mínima de 15 mm para codo, muñeca y TCP, autocolisión calculada con la cinemática (30 mm entre herramienta y brazo superior, 45 mm entre la columna de la base y el antebrazo o la herramienta) y velocidad máxima de cada articulación (1,0 rad/s en cintura, muñeca y pinza; 0,8 rad/s en hombro y codo). Si una muestra falla no se envía ningún comando.
7. **Acercamiento.** Si el robot está a más de 1° de la primera muestra, se acerca con una trayectoria quíntica a la mitad de la velocidad máxima más baja de las articulaciones, también verificada.
8. **Envío.** Por cada muestra el programa suma el offset de `calibracion.yaml`, publica los cinco ángulos en `/pincher/command` y espera hasta el instante de la siguiente muestra. En cada paso lee el último `/joint_states` y lo guarda junto con el valor deseado.
9. **Cierre.** Al terminar la trayectoria se mantiene la meta un tiempo de asentamiento, se calcula el error articular (máximo y RMSE) y se guarda el CSV con el deseado y el medido. Con `Ctrl+C` se ordena al robot quedarse en la posición que tiene.

El diagrama de flujo de la sección 7 resume la ejecución.

## 6. Comunicación con los servos

`pincher_lab5` no habla con los motores: publica ángulos en ROS 2 y el nodo `pincher_controller` (`pincher_control/control_servo.py`, de la guía 06) los traduce a paquetes del **DynamixelSDK**. El mismo `/pincher/command` lo recibe también el controlador sin hardware y el puente de Gazebo, por eso el código de la práctica no cambia entre simulación y robot real.

```mermaid
flowchart LR
  L["lab5<br/>trayectoria"] -->|"/pincher/command<br/>JointState, 50 Hz"| C["pincher_controller<br/>(rclpy)"]
  C -->|"DynamixelSDK<br/>protocolo 1.0"| U["U2D2 / USB serie<br/>1 Mbaud"]
  U -->|"bus TTL half-duplex"| S["AX-12A<br/>IDs 1 a 5"]
  S -->|"Present Position<br/>(lectura a 20 Hz)"| C
  C -->|"/joint_states"| L
```

| Elemento | Detalle |
|---|---|
| Entra | `/pincher/command` (`JointState`, radianes), `/pincher/profile_velocity` (`UInt32`) |
| Sale | `/joint_states` y `/pincher/status` |
| Servicios | `/pincher/home`, `/pincher/software_stop`, `/pincher/torque_enable` |
| Parámetros | `motor_model`, `use_hardware`, `port`, `baudrate` (1 000 000), `dxl_ids` [1..5], `joint_signs` [1, −1, −1, −1, 1], `joint_offsets_rad`, `home_positions`, `moving_speed` (100), `torque_limit`, `read_rate_hz` (20) |
| Sin hardware | `use_hardware:=false`: el nodo simula el estado y publica `/joint_states` |
| Gazebo | `gz_command_bridge` recibe el mismo `/pincher/command` y publica `/joint_states` |

### Qué ocurre con cada comando

1. **Recepción.** `command_callback` recibe el `JointState` con las cinco articulaciones. La suscripción tiene una cola de 10 mensajes.
2. **Conversión.** Cada ángulo del URDF se pasa a unidades del servo:

   ```text
   rad_motor = ( q − offset ) / signo
   raw       = round( 512 + rad_motor · 1023 / radianes(300°) )     (AX-12A: 0 a 1023, centro 512, 1 cuenta = 0,29°)
   ```

   y se limita a 0–1023. La lectura hace la operación inversa. Los offsets (sección 3.4) hacen que $q = 0$ del URDF sea la pose L del robot.
3. **Escritura.** Por cada articulación se escribe el registro *Goal Position* (`write2ByteTxRx`): **cinco escrituras seguidas, una por servo**, y cada una espera la respuesta del servo. Si falla se reintenta hasta tres veces limpiando el puerto entre intentos.
4. **Movimiento.** Cada servo cierra su propio lazo de posición hacia la meta recibida, con la velocidad del registro *Moving Speed*; el controlador no implementa un PD en software. Como las metas llegan cada 20 ms y siguen la misma curva $s(\tau)$, las articulaciones avanzan juntas en el modo simultáneo.
5. **Lectura.** Un temporizador de 20 Hz lee *Present Position* de los cinco servos, también uno por uno, convierte a radianes y publica `/joint_states`. El cliente de `lab5` guarda en cada muestra de 50 Hz el último `/joint_states` recibido, de modo que el valor medido se renueva cada 50 ms y se repite en las muestras intermedias.

### Carga del bus

| Flujo | Frecuencia | Transacciones por segundo |
|---|---|---|
| Metas de las cinco articulaciones | 50 Hz × 5 servos | 250 escrituras |
| Posición actual de los cinco servos | 20 Hz × 5 servos | 100 lecturas |
| **Total** | | **≈ 350 transacciones con respuesta por segundo** |

Todas pasan por un solo puerto serie y por un nodo con un solo hilo (`rclpy.spin`): una lectura lenta retrasa las escrituras que siguen y una escritura lenta retrasa el siguiente `/joint_states`. A 1 Mbaud cada paquete ocupa el cable una fracción de milisegundo; el tiempo real de cada transacción lo marca el adaptador USB (temporizador de latencia del FTDI, que `scripts/preparar_puerto.sh` fija en 1 ms) y, cuando el adaptador se pasa a una máquina virtual, la virtualización del USB.

### Movimiento a saltos con el robot real

Con el robot real y el U2D2 pasado a la máquina virtual el movimiento avanzaba a tirones. La causa fue el bus de comunicación junto con la máquina virtual: cada transacción tarda más de lo previsto, las ≈ 350 por segundo no caben, las metas se atrasan y el servo, que va hacia la última meta que recibió, se mueve a pasos. En simulación (`--sim` y Gazebo) el movimiento es continuo porque no hay bus físico. Los reintentos de la sección 3.4 evitan que una lectura fallida detenga la ejecución, pero no reducen la carga.

### Mejoras de la comunicación

- **Una escritura para los cinco servos.** El DynamixelSDK ofrece `GroupSyncWrite`, que envía todas las metas en un solo paquete: de 250 escrituras por segundo se pasa a 50, y las articulaciones reciben su meta en el mismo instante.
- **Menos lecturas.** Bajar `read_rate_hz` o leer solo las articulaciones que se mueven reduce las 100 lecturas por segundo.
- **Cola de un mensaje.** Con una profundidad de cola de 1 en `/pincher/command` el controlador usa siempre la meta más reciente y no acumula metas atrasadas.
- **Lectura y escritura en hilos separados.** Un `MultiThreadedExecutor` con grupos de callbacks distintos evita que una lectura bloquee las escrituras.
- **Menor frecuencia de metas.** Publicar a 25 Hz en lugar de 50 Hz reduce a la mitad las escrituras; el servo interpola entre metas.
- **U2D2 sin virtualización.** Conectarlo directamente al computador que corre el controlador (o a una Raspberry Pi con ROS 2) elimina la capa de USB virtual.
- **Medir antes y después.** Registrar el tiempo de cada transacción y la tasa de `/joint_states` permite comprobar cuánto mejora cada cambio.

## 7. Diagramas de flujo

Acciones generales del robot:

![Flujo general](docs/img/flujo_general.png)

Ejecución de cualquier trayectoria:

![Flujo de ejecución](docs/img/flujo_ejecucion.png)

Coreografía:

![Flujo coreografía](docs/img/flujo_coreografia.png)

Los de teach and repeat y figuras están en las actividades 13 y 14. Las fuentes `.dot` están en `docs/src/` y se regeneran con `scripts/generar_docs.py`.

## 8. Plano de planta

![Plano de planta](docs/img/plano_planta.png)

El alcance (326 mm) y la huella de la base (120 × 190 mm) salen del modelo; las medidas de la mesa y la posición del portátil están definidas en `scripts/generar_docs.py` (función `plano_planta`).

## 9. Pruebas automáticas

```bash
cd ros2_ws/src/pincher_lab5
python3 -m pytest -q test
```

28 pruebas: FK de las cinco configuraciones, ida y vuelta de la IK, inalcanzables, perfiles de interpolación, secuencial vs simultáneo, bloqueo por límites y por velocidad, las cinco configuraciones del laboratorio, recuperación del offset de calibración, cuatro pruebas senoidales, figuras dentro de límites, coreografía de más de 45 s, parada con `Ctrl+C` y cuatro del cero del servo (servos centrados dejan el brazo vertical, valores crudos de $q = 0$, ida y vuelta y XL430 sin offsets).

Estas pruebas usan el simulador interno. Las de `pincher_gazebo` (`cd ros2_ws/src/pincher_gazebo && python3 -m pytest -q test`) comprueban el mapeo de comandos, el modelo generado y la lógica de la escena del proyecto (22 pruebas; 2 se omiten fuera del repositorio del proyecto). La comunicación con ROS 2 Lyrical, Gazebo y el robot real se verifica ejecutando las actividades.

## 10. Video

Introducción de LabSIR: [introducción](https://drive.google.com/file/d/1wSxw7m7n5hXOtkc8C0H0lLAxTx3BqQSe/view?usp=sharing).

| Video | Contenido | Enlace |
|---|---|---|
| Laboratorio No. 05 | Actividades 2 a 15 y simulación en Gazebo | <!-- ENLACE_YOUTUBE --> |

## 11. Conclusiones individuales

**David Felipe Ruiz Reyes**

Las rutinas de las actividades 2 a 15 funcionaron: el robot recorrió las configuraciones, las trayectorias, las figuras y la coreografía sin salirse de los límites, y la misma herramienta `lab5` sirvió para el simulador interno, Gazebo y el robot real sin cambiar el código. Lo que más me sirvió fue que todas las trayectorias pasan por una sola rutina que revisa límites, altura mínima, autocolisión y velocidad antes de enviar el primer comando: cuando algo estaba mal el programa se negaba a moverse en lugar de mover el robot. La cinemática inversa en forma cerrada (desacople de la muñeca y ley de cosenos) dio la misma pose que la directa en las 3000 poses de prueba, y ver la diferencia entre mover las articulaciones al tiempo o una a una dejó claro por qué el movimiento simultáneo es más rápido y más suave. Con el robot real aprendí que el cero del servo y el cero del URDF no coinciden y que hay que corregirlo con offsets para que $q = 0$ sea la misma pose en todos lados.

**Marbel Alexandra Garavito Cordero**

Las rutinas se ejecutaron bien de principio a fin y los resultados en simulación y en el robot coincidieron con lo esperado: las gráficas del ángulo deseado frente al medido siguen la trayectoria con un retardo pequeño, y los perfiles quíntico y cúbico arrancan y frenan más suave que el lineal. También entendí que la comunicación con los motores es un límite real: el controlador escribe y lee cada servo por separado en un solo bus, y con el adaptador pasado a la máquina virtual cada transacción tarda más. Por eso el controlador espera y reintenta hasta tres veces, limpiando el puerto, antes de informar un error, y aun así el movimiento puede avanzar a tirones. Conectar el U2D2 directo al computador y mandar las metas de los cinco servos en un solo paquete son las mejoras que haría. Además, tener pruebas automáticas y un simulador interno permitió corregir el código antes de mover el robot.

## 12. Referencias

[1] LabSIR, *Laboratorio No. 05 - Cinemática - Pincher Phantom X100*, Robótica 2026-II.
[2] LabSIR, *Guía 06: PhantomX Pincher X100 con ROS 2 Lyrical*, repositorio `Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical`.
[3] LabSIR, *Guía 02: Instalación de ROS 2 Lyrical en Ubuntu 26.04*.
[4] J. J. Craig, *Introduction to Robotics: Mechanics and Control*, 4.ª ed., Pearson, 2018.
[5] ROBOTIS, *DYNAMIXEL SDK*, e-Manual.
[6] Open Robotics, *Gazebo Sim (Jetty)* y `ros_gz`, <https://gazebosim.org/docs>.
