# Laboratorio No. 04 — Robótica de Desarrollo: Intro a ROS 2 Lyrical Luth (Turtlesim)

**Universidad Nacional de Colombia — Robótica 2026-II**

| Integrante | Iniciales |
|---|---|
| Marbel Alexandra Garavito Cordero | M, A, G, C |
| David Felipe Ruiz Reyes | D, F, R |

**Entorno:** Ubuntu 26.04 LTS (máquina virtual en VirtualBox) · ROS 2 Lyrical Luth · Python 3 + `rclpy`

📹 **Video explicativo:** 

[![Video de la práctica](https://img.youtube.com/vi/GbGDf1CDEUI/hqdefault.jpg)](https://youtu.be/GbGDf1CDEUI)

## Tabla de contenidos
1. [Descripción general](#1-descripción-general)
2. [Estructura del repositorio](#2-estructura-del-repositorio)
3. [Instalación y ejecución](#3-instalación-y-ejecución)
4. [Control manual de la tortuga](#4-control-manual-de-la-tortuga)
5. [Funciones automáticas](#5-funciones-automáticas)
6. [Dibujo de letras personalizadas](#6-dibujo-de-letras-personalizadas)
7. [Sistema líder-seguidor](#7-sistema-líder-seguidor)
8. [Arquitectura ROS 2: nodos, tópicos y servicios](#8-arquitectura-ros-2-nodos-tópicos-y-servicios)
9. [Verificación de la arquitectura con comandos](#9-verificación-de-la-arquitectura-con-comandos)
10. [Diagrama de flujo](#10-diagrama-de-flujo)
11. [Decisiones de diseño](#11-decisiones-de-diseño)
12. [Evidencias de funcionamiento](#12-evidencias-de-funcionamiento)
13. [Conclusiones](#13-conclusiones)
14. [Referencias](#14-referencias)

---

## 1. Descripción general

El objetivo del laboratorio es controlar la tortuga del simulador **turtlesim** usando nodos propios de ROS 2 escritos en Python con `rclpy`, sin usar el nodo `turtle_teleop_key`. La solución tiene dos nodos:

| Nodo | Archivo | Función |
|---|---|---|
| `turtle_controller` | `move_turtle.py` | Lee el teclado y controla a `turtle1`: movimiento manual, cuadrado, triángulo, reinicio, lápiz, trayectoria automática, parada y letras con las iniciales del equipo. |
| `turtle_follower` | `turtle_follower.py` | Crea a `turtle2` con el servicio `/spawn` y la hace seguir automáticamente a `turtle1`. |

Ambos nodos usan los tres mecanismos básicos de comunicación de ROS 2:
- **Publicación** de comandos de velocidad (`geometry_msgs/msg/Twist`).
- **Suscripción** a la posición de las tortugas (`turtlesim_msgs/msg/Pose`).
- **Servicios** para crear tortugas, teletransportarlas, borrar el dibujo y configurar el lápiz.

---

## 2. Estructura del repositorio

```
.
├── README.md
├── my_turtle_controller/              # paquete de ROS 2 (ament_python)
│   ├── package.xml
│   ├── setup.py                       # registra los ejecutables move_turtle y turtle_follower
│   ├── setup.cfg
│   ├── resource/
│   ├── test/
│   └── my_turtle_controller/
│       ├── __init__.py
│       ├── move_turtle.py             # nodo turtle_controller (teclado, figuras, letras)
│       └── turtle_follower.py         # nodo turtle_follower (líder-seguidor)
└── evidencias/                        # capturas de pantalla
```

---

## 3. Instalación y ejecución

### 3.1 Compilar el paquete

```bash
mkdir -p ~/ros2_ws/src
cp -r my_turtle_controller ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Dependencias declaradas en `package.xml`: `rclpy`, `geometry_msgs`, `turtlesim_msgs`, `std_srvs`.

### 3.2 Ejecutar (tres terminales)

```bash
# Terminal 1: simulador
ros2 run turtlesim turtlesim_node

# Terminal 2: control con teclado (hacer clic en esta terminal para usar las teclas)
ros2 run my_turtle_controller move_turtle

# Terminal 3: tortuga seguidora
ros2 run my_turtle_controller turtle_follower
```

La seguidora acepta parámetros, por ejemplo para no dejar rastro:

```bash
ros2 run my_turtle_controller turtle_follower --ros-args -p draw_trail:=false
```

### 3.3 Mapa de teclas

| Tecla | Acción |
|---|---|
| ↑ | Avanzar |
| ↓ | Retroceder |
| ← | Girar a la izquierda |
| → | Girar a la derecha |
| `s` | Dibujar un cuadrado |
| `t` | Dibujar un triángulo equilátero |
| `r` | Reiniciar la posición de la tortuga (centro) y borrar el dibujo |
| `p` | Activar / desactivar el lápiz |
| `a` | Activar / desactivar la trayectoria automática |
| `q` | Detener completamente la tortuga |
| `m`, `g`, `c`, `d`, `f` | Dibujar las letras M, G, C, D, F |
| `Shift + A`, `Shift + R` | Dibujar las letras A y R |
| `Ctrl + C` | Salir del programa |

> **Conflicto de teclas:** las iniciales del equipo incluyen la **A** (Alexandra) y la **R** (Ruiz, Reyes), pero `a` y `r` ya están reservadas para la trayectoria automática y el reinicio. Por eso las acciones usan la **minúscula** y las letras A y R se dibujan con **Shift** (mayúscula). Las demás letras funcionan con o sin Shift.

---

## 4. Control manual de la tortuga

`move_turtle.py` lee el teclado **directamente desde la terminal**, sin `turtle_teleop_key`:

1. Al iniciar, la terminal se pone en modo *cbreak* (`tty.setcbreak`), así cada tecla llega sin presionar Enter y sin mostrarse en pantalla.
2. Un **hilo aparte** (`KeyboardReader`) lee los bytes con `select` + `os.read` y los traduce a teclas. Las flechas llegan como secuencias de escape `ESC [ A/B/C/D`.
3. Las teclas se guardan en una **cola** (`queue.Queue`) que el nodo consume en su timer de 100 Hz.

Cada pulsación de flecha publica en `/turtle1/cmd_vel` un `Twist` durante **0.25 s**:

| Flecha | `linear.x` [u/s] | `angular.z` [rad/s] |
|---|---|---|
| ↑ | +2.0 | 0 |
| ↓ | −2.0 | 0 |
| ← | 0 | +2.0 |
| → | 0 | −2.0 |

Si la tecla se mantiene presionada, la repetición automática del teclado prolonga el movimiento. Cualquier flecha cancela la rutina automática que esté en curso.

Al salir con `Ctrl + C` se publica velocidad cero y se restaura la configuración original de la terminal (**finalización segura**).

---

## 5. Funciones automáticas

Todas las acciones están implementadas como **métodos independientes** de la clase `TurtleController`:

| Tecla | Método | Descripción |
|---|---|---|
| `s` | `draw_square()` | Cuadrado de lado 2.0 |
| `t` | `draw_triangle()` | Triángulo equilátero de lado 2.5 |
| `r` | `reset_turtle()` | Servicios `/turtle1/teleport_absolute` (al centro, θ = 0) y `/clear` |
| `p` | `toggle_pen()` | Servicio `/turtle1/set_pen` con `off = 0` o `off = 1` |
| `a` | `toggle_auto()` | Trayectoria automática sin salir de la ventana |
| `q` | `stop_all()` | Cancela todo y publica velocidad cero |

### 5.1 Cuadrado y triángulo: velocidades y tiempos

| Figura | Lado | Velocidad lineal | Tiempo por lado | Giro por vértice | Velocidad angular máx. |
|---|---|---|---|---|---|
| Cuadrado | 2.0 u | 1.0 u/s | 2.0 s | 90° | 2.0 rad/s |
| Triángulo | 2.5 u | 1.25 u/s | 2.0 s | 120° (externo) | 2.0 rad/s |

- **Lados (lazo abierto):** la tortuga avanza a velocidad constante durante el tiempo calculado como `t = lado / v`.
- **Vértices (lazo cerrado):** la tortuga gira hasta alcanzar el ángulo acumulado (90°, 180°, 270°, 360° para el cuadrado; 120°, 240°, 360° para el triángulo), midiendo su orientación con `/turtle1/pose`. La velocidad angular es proporcional al error, `w = 4·e`, limitada a ±2.0 rad/s.

En una primera versión los giros también eran por tiempo, y las figuras salían torcidas porque la máquina virtual introduce pequeños retrasos. Cerrar el lazo solo en los vértices corrigió el problema y mantuvo la definición de velocidades y tiempos para los lados.

Antes de cada figura, el método `_figure_prelude()` revisa si la figura cabe en la ventana. Si no cabe, reubica la tortuga sin dibujar.

### 5.2 Trayectoria automática (tecla `a`)

En la zona segura la tortuga avanza a 2.0 u/s con una velocidad angular ondulada, `w = 1.2·sin(0.8·t)`. Si se acerca a menos de **1.5 u** de cualquier pared, calcula el ángulo hacia el centro de la ventana y gira hacia él:

```
error = atan2(5.54 − y, 5.54 − x) − θ
w = 4·error (límite ±2.5 rad/s)
v = 0.4 si |error| > 0.6 rad, si no 1.5 u/s
```

Así la tortuga recorre la ventana indefinidamente sin salirse de los límites, hasta que se presiona `a` o `q`.

---

## 6. Dibujo de letras personalizadas

Cada letra se define en el diccionario `LETTER_STROKES` como una lista de **trazos**. Cada trazo es una lista de puntos `(x, y)` en una caja de 1.6 × 2.0 unidades, con origen en la esquina inferior izquierda. Entre trazos el lápiz se levanta. Las letras curvas (G, C, D, R) se aproximan con la función `arc_points()`, que genera puntos sobre un arco de elipse.

| Letra | Nombre | Trazos |
|---|---|---|
| M | **M**arbel | Palo izquierdo, dos diagonales al centro y palo derecho |
| A | **A**lexandra | "V" invertida + barra horizontal |
| G | **G**aravito | Arco de 50° a 330° + gancho hacia adentro |
| C | **C**ordero | Arco de 50° a 310° |
| D | **D**avid | Palo vertical + medio óvalo |
| F | **F**elipe | Techo y palo + barra media |
| R | **R**uiz, **R**eyes | Palo + "barriga" en arco + pierna diagonal |

El método `draw_letter()` recorre los puntos con un **controlador "ir a un punto"** en lazo cerrado:
1. **Fase de giro:** gira en el sitio hasta mirar al punto objetivo (`w = 4·e`). Si el error inicial es menor que 0.6 rad, como pasa entre puntos de un arco, se salta este giro.
2. **Fase de avance:** `v = 2.5·d` (entre 0.4 y 1.5 u/s) y `w = 4·e`, hasta quedar a menos de 0.03 u del punto.

Las letras funcionan como una **máquina de escribir**: la primera letra de una palabra empieza en el borde izquierdo, cada letra deja la tortuga lista a la derecha para la siguiente y, si no cabe, salta a la línea de abajo. Así, `r` → `m` → `Shift+A` → `g` → `c` escribe **MAGC** en una fila.

---

## 7. Sistema líder-seguidor

El nodo `turtle_follower`:

1. Llama al servicio **`/spawn`** para crear a `turtle2` en (2.0, 2.0). Si ya existe, turtlesim responde con un nombre vacío y el nodo la reutiliza.
2. Configura su lápiz en verde con **`/turtle2/set_pen`**.
3. Se suscribe a **`/turtle1/pose`** (líder) y **`/turtle2/pose`** (seguidora).
4. Cada 0.05 s (20 Hz) calcula y publica en **`/turtle2/cmd_vel`**:

```
d = √((x1 − x2)² + (y1 − y2)²)           distancia entre tortugas
φ = atan2(y1 − y2, x1 − x2)              dirección hacia la líder
e = φ − θ2  (normalizado a [−π, π])      error de orientación

si d > 1.0:  v = 1.2·(d − 1.0)·max(0, cos e)   (máx. 3.0 u/s)
             w = 5.0·e                         (máx. ±6.0 rad/s)
si no:       v = 0,  w = 0
```

El factor `cos e` hace que la seguidora primero gire hacia la líder y después avance. La distancia de seguimiento (1.0) evita que las tortugas se choquen. Las ganancias y la distancia son **parámetros de ROS 2** (`follow_distance`, `k_linear`, `k_angular`, `draw_trail`).

---

## 8. Arquitectura ROS 2: nodos, tópicos y servicios

![rqt_graph](evidencias/15_rqt_graph.png)

### Nodos
| Nodo | Origen |
|---|---|
| `/turtlesim` | Simulador (`turtlesim_node`) |
| `/turtle_controller` | Nodo propio (`move_turtle.py`) |
| `/turtle_follower` | Nodo propio (`turtle_follower.py`) |

### Tópicos
| Tópico | Tipo | Publica | Se suscribe |
|---|---|---|---|
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | `turtle_controller` | `turtlesim` |
| `/turtle1/pose` | `turtlesim_msgs/msg/Pose` | `turtlesim` | `turtle_controller`, `turtle_follower` |
| `/turtle2/cmd_vel` | `geometry_msgs/msg/Twist` | `turtle_follower` | `turtlesim` |
| `/turtle2/pose` | `turtlesim_msgs/msg/Pose` | `turtlesim` | `turtle_follower` |

### Servicios usados
| Servicio | Tipo | Usado por | Para qué |
|---|---|---|---|
| `/spawn` | `turtlesim_msgs/srv/Spawn` | `turtle_follower` | Crear a `turtle2` |
| `/turtle1/set_pen` | `turtlesim_msgs/srv/SetPen` | `turtle_controller` | Lápiz on/off (`p`) y trazos de figuras |
| `/turtle1/teleport_absolute` | `turtlesim_msgs/srv/TeleportAbsolute` | `turtle_controller` | Reinicio (`r`), orientar y reubicar antes de cada figura |
| `/clear` | `std_srvs/srv/Empty` | `turtle_controller` | Borrar el dibujo al reiniciar |
| `/turtle2/set_pen` | `turtlesim_msgs/srv/SetPen` | `turtle_follower` | Rastro verde de la seguidora |

---

## 9. Verificación de la arquitectura con comandos

Todos los comandos se ejecutaron con los tres nodos corriendo.

### `ros2 node list`
Lista los nodos activos en el grafo de ROS 2. Aparecen el simulador (`/turtlesim`) y los dos nodos propios (`/turtle_controller`, `/turtle_follower`), lo que confirma que se registraron correctamente.

![node list](evidencias/10_node_list.png)

### `ros2 topic list`
Muestra todos los tópicos disponibles. Por cada tortuga aparecen `cmd_vel` (entrada de velocidad), `pose` (salida de posición) y `color_sensor`. `/rosout` y `/parameter_events` son tópicos internos de ROS 2 para logs y parámetros.

![topic list](evidencias/11_topic_list.png)

### `ros2 topic echo /turtle1/pose`
Imprime en tiempo real los mensajes del tópico: posición `x`, `y`, orientación `theta` y velocidades lineal y angular de `turtle1`. Es la información que leen `turtle_controller`, para los giros y el controlador de letras, y `turtle_follower`, para seguir a la líder. Turtlesim la publica unas 60 veces por segundo.

![topic echo pose](evidencias/12_topic_echo_pose.png)

### `ros2 topic info /turtle1/cmd_vel`
Muestra el tipo de mensaje (`geometry_msgs/msg/Twist`) y cuántos nodos publican y se suscriben. Hay **1 publicador** (`turtle_controller`) y **1 suscriptor** (`turtlesim`). Esto evidencia que el control se hace exclusivamente desde el nodo propio, sin `turtle_teleop_key`.

![topic info cmd_vel](evidencias/13_topic_info_cmd_vel.png)

### `ros2 service list`
Lista los servicios disponibles. La captura se filtró con `grep -v -e parameter -e type_description` para ocultar los servicios internos de parámetros. Se ven `/spawn`, `/kill`, `/reset`, `/clear` y los servicios `set_pen`, `teleport_absolute` y `teleport_relative` de cada tortuga, que son los que usa la solución.

![service list](evidencias/14_service_list.png)

### `rqt_graph`
Representa gráficamente el grafo de ROS 2: los óvalos son nodos y los rectángulos son tópicos. Se observa cómo `turtle_controller` publica en `/turtle1/cmd_vel`, `turtlesim` publica las poses, y `turtle_follower` lee ambas poses y publica en `/turtle2/cmd_vel`. Los servicios no aparecen en `rqt_graph` porque es una comunicación de petición-respuesta, no un flujo continuo de mensajes.

![rqt_graph](evidencias/15_rqt_graph.png)

---

## 10. Diagrama de flujo

```mermaid
flowchart TD
    subgraph C["Nodo turtle_controller (move_turtle.py)"]
        A0([Inicio]) --> A1["rclpy.init()<br/>Crear nodo turtle_controller"]
        A1 --> A2{"¿Servicios de turtlesim<br/>disponibles?"}
        A2 -- No --> AX(["Mostrar error:<br/>abrir turtlesim_node"])
        A2 -- Sí --> A3["Crear publicador /turtle1/cmd_vel,<br/>suscriptor /turtle1/pose<br/>y clientes de servicios"]
        A3 --> A4["Iniciar hilo lector de teclado<br/>y timer de 100 Hz"]
        A4 --> A5["Leer teclas de la cola"]
        A5 --> A6{"¿Qué tecla?"}
        A6 -- "Flechas" --> B1["Control manual:<br/>Twist durante 0.25 s"]
        A6 -- "s / t" --> B2["Trayectoria automática:<br/>encolar cuadrado o triángulo"]
        A6 -- "m g c d f / A R" --> B3["Dibujo de letras:<br/>encolar trazos de la letra"]
        A6 -- "a" --> B4["Activar trayectoria<br/>que evita las paredes"]
        A6 -- "r / p" --> B5["Servicios: teleport_absolute,<br/>clear, set_pen"]
        A6 -- "q" --> B6["Detención: cancelar todo<br/>y velocidad 0"]
        A6 -- "Ninguna" --> B7["Continuar rutina<br/>en curso"]
        B1 & B2 & B3 & B4 & B5 & B6 & B7 --> A7["Ejecutar un paso<br/>de la cola de segmentos"]
        A7 --> A8["Publicar Twist en<br/>/turtle1/cmd_vel"]
        A8 --> A9["Leer posición en<br/>/turtle1/pose"]
        A9 --> A10{"¿Ctrl + C?"}
        A10 -- No --> A5
        A10 -- Sí --> A11(["Finalización segura:<br/>velocidad 0, restaurar terminal,<br/>destruir nodo"])
    end

    subgraph F["Nodo turtle_follower (turtle_follower.py)"]
        F0([Inicio]) --> F1["Llamar /spawn<br/>para crear turtle2"]
        F1 --> F2["Suscribirse a /turtle1/pose<br/>y /turtle2/pose"]
        F2 --> F3["Timer 20 Hz: leer posición<br/>de ambas tortugas"]
        F3 --> F4["Calcular distancia d<br/>y error angular e"]
        F4 --> F5{"¿d > 1.0?"}
        F5 -- Sí --> F6["v = k_l·(d − 1)·cos e<br/>w = k_a·e"]
        F5 -- No --> F7["v = 0, w = 0"]
        F6 & F7 --> F8["Publicar Twist en<br/>/turtle2/cmd_vel"]
        F8 --> F9{"¿Ctrl + C?"}
        F9 -- No --> F3
        F9 -- Sí --> F10(["Velocidad 0 y<br/>destruir nodo"])
    end

    A9 -.->|"/turtle1/pose"| F3
```

---

## 11. Decisiones de diseño

- **Ejecución no bloqueante.** Ninguna función usa `time.sleep` ni bucles largos. Las figuras y letras se convierten en una **cola de segmentos** (`vel`, `wait`, `goto`, `turn_to`, `pen`, `teleport`, `face`, `origin`, `clear`) que un timer de 100 Hz ejecuta paso a paso. Así el nodo sigue atendiendo teclas, poses y servicios mientras dibuja, y `q` o cualquier flecha pueden interrumpir una rutina.
- **Servicios asíncronos y en orden.** Las llamadas a servicios usan `call_async()`. La cola espera a que cada respuesta llegue antes de seguir, para que, por ejemplo, el lápiz se apague *antes* de teletransportar la tortuga.
- **Lectura de teclado en un hilo.** El hilo `KeyboardReader` solo produce teclas y el timer las consume (patrón productor-consumidor), así la lectura de la terminal nunca bloquea el nodo.
- **Lazo cerrado donde la precisión importa.** Las letras y los vértices de las figuras usan la pose real (`/turtle1/pose`) para no acumular errores por los retrasos de la máquina virtual.
- **Manejo de errores básicos.** El nodo verifica que la terminal sea interactiva, espera hasta 5 s a que existan los servicios de turtlesim y muestra un mensaje claro si faltan. Además, cada segmento tiene un tiempo máximo (15 s) y los servicios no disponibles se omiten con una advertencia.
- **Finalización segura.** Al cerrar se publica velocidad cero, se restaura la terminal y se destruye el nodo.

---

## 12. Evidencias de funcionamiento

### Movimiento manual
![Movimiento manual](evidencias/01_movimiento_manual.png)

### Figuras geométricas
| Cuadrado (`s`) | Triángulo (`t`) |
|---|---|
| ![Cuadrado](evidencias/02_cuadrado.png) | ![Triángulo](evidencias/03_triangulo.png) |

### Letras personalizadas
| Alexandra: M A G C | David: D F R |
|---|---|
| ![MAGC](evidencias/04_iniciales_alexandra_MAGC.png) | ![DFR](evidencias/05_iniciales_david_DFRR.png) |

### Lápiz on/off y trayectoria automática
| Lápiz (`p`) | Trayectoria automática (`a`) |
|---|---|
| ![Lápiz](evidencias/06_lapiz_on_off.png) | ![Automática](evidencias/07_trayectoria_automatica.png) |

### Sistema líder-seguidor
| Simulador | Terminal de `turtle_follower` |
|---|---|
| ![Líder-seguidor](evidencias/08_lider_seguidor.png) | ![Seguidor terminal](evidencias/09_seguidor_terminal.png) |

### Comandos de inspección
Ver la [sección 9](#9-verificación-de-la-arquitectura-con-comandos).

---

## 13. Conclusiones

- ROS 2 separa claramente **quién produce** y **quién consume** la información. El simulador no sabe quién lo controla: solo escucha `/turtle1/cmd_vel`. Por eso fue posible reemplazar `turtle_teleop_key` por un nodo propio sin modificar turtlesim.
- Los **tópicos** sirvieron para flujos continuos (velocidades y poses) y los **servicios** para acciones puntuales con respuesta (crear tortugas, teletransportar, cambiar el lápiz, borrar). Elegir el mecanismo adecuado simplificó el diseño.
- El control en **lazo abierto** (velocidad × tiempo) es simple, pero sensible a los retrasos del sistema. En la máquina virtual las esquinas salían torcidas. Usar la pose como realimentación en los giros y en las letras dio figuras precisas.
- Diseñar el nodo como **no bloqueante**, con una cola de tareas y un timer, permitió combinar control manual, figuras, letras, trayectoria automática y seguimiento sin congelar el programa.
- El sistema líder-seguidor mostró cómo dos nodos independientes pueden coordinarse **solo a través de tópicos**: la seguidora no se comunica con `turtle_controller`, únicamente lee la pose que publica turtlesim.
- Herramientas como `ros2 node list`, `ros2 topic info` y `rqt_graph` fueron clave para verificar y depurar la arquitectura de comunicación.

### Aportes del equipo
| Integrante | Aportes |
|---|---|
| Marbel Alexandra Garavito Cordero | Desarrollo de los puntos del laboratorio: control manual, figuras, letras y sistema líder-seguidor en Python; pruebas y capturas de evidencia. |
| David Felipe Ruiz Reyes | Creación y organización del repositorio de GitHub: estructura de carpetas, README y documentación. |

Finalmente, nos reunimos para integrar todas las partes, probar la solución completa en ROS 2 Lyrical y revisar juntos la documentación.

---

## 14. Referencias

1. LabSIR UN. *Intro Linux*. https://github.com/labsir-un/ROB_Intro_Linux
2. LabSIR UN. *Instalación de ROS 2 Lyrical en Ubuntu 26.04*. https://github.com/labsir-un/Robotica_2026-II_Instalacion_ROS2_Lyrical_Ubuntu_26.04
3. LabSIR UN. *Turtlesim con ROS 2 Lyrical*. https://github.com/labsir-un/Robotica_2026-II_Turtlesim_ROS2_Lyrical
4. LabSIR UN. *Arquitectura de funcionamiento de ROS 2*. https://github.com/labsir-un/Robotica_2026-II_Arquitectura_Funcionamiento_ROS2_Graph
5. Open Robotics. *ROS 2 Lyrical Luth Documentation*. https://docs.ros.org/en/lyrical/
6. Open Robotics. *Using turtlesim, ros2, and rqt*. https://docs.ros.org/en/lyrical/Tutorials/Beginner-CLI-Tools/Introducing-Turtlesim/Introducing-Turtlesim.html
