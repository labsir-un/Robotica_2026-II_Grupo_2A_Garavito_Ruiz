# Laboratorio No. 03: Robótica industrial con EPSON T3-401S y EPSON RC+ 7.0

**Universidad Nacional de Colombia · Robótica 2026-II**

**Integrantes:** David Felipe Ruiz Reyes · Marbel Alexandra Garavito Cordero

**Tarea:** trasladar dos huevos sobre una cubeta de 30 alveolos (6 × 5) siguiendo un recorrido de caballo de ajedrez, con un robot SCARA EPSON T3-401S, una ventosa de vacío y un programa en SPEL+.

La explicación detallada del procedimiento está en la [guía de solución](docs/GUIA_SOLUCION.md).

## Contenido

1. [Comparación de robots: MH6, IRB 140 y T3-401S](#1-comparación-de-robots-mh6-irb-140-y-t3-401s)
2. [Home del T3-401S](#2-home-del-t3-401s)
3. [Jog](#3-jog)
4. [Niveles de velocidad](#4-niveles-de-velocidad)
5. [EPSON RC+ 7.0](#5-epson-rc-70)
6. [RC+, RoboDK y RobotStudio](#6-rc-robodk-y-robotstudio)
7. [Tipos de trayectoria](#7-tipos-de-trayectoria)
8. [Gripper de vacío](#8-gripper-de-vacío)
9. [Recorrido de caballo](#9-recorrido-de-caballo)
10. [Código Python: generación y verificación de rutas](#10-código-python-generación-y-verificación-de-rutas)
11. [Videos y evidencias](#11-videos-y-evidencias)

---

## 1. Comparación de robots: MH6, IRB 140 y T3-401S

| Característica | Yaskawa Motoman MH6 | ABB IRB 140 | EPSON T3-401S |
|---|---|---|---|
| Arquitectura | Antropomórfico | Antropomórfico compacto | SCARA |
| Grados de libertad | 6 (6 rotacionales) | 6 (6 rotacionales) | 4 (R-R-P-R) |
| Carga | 6 kg | 6 kg | 1 kg nominal / 3 kg máx. |
| Alcance horizontal | 1422 mm | 810 mm (al eje 5) | 400 mm (225 + 175) |
| Alcance vertical / carrera Z | 2486 mm | — | 150 mm |
| Repetibilidad | ±0,08 mm | ±0,03 mm | ±0,02 mm (XY y Z); ±0,02° (U) |
| Masa del brazo | 130 kg | 98 kg | 16 kg |
| Rangos articulares | S ±170°, L +155/−90°, U +250/−175°, R ±180°, B +225/−45°, T ±360° | 1: 360°, 2: 200°, 3: 280°, 4: sin límite (400° de fábrica), 5: 240°, 6: sin límite (800° de fábrica) | J1 ±132°, J2 ±141°, J3 150 mm, J4 ±360° |
| Velocidad máxima | S 220, L 200, U 220, R 410, B 410, T 610 °/s | 200, 200, 260, 360, 360, 450 °/s; TCP 2,5 m/s | J1+J2 3700 mm/s; J3 1000 mm/s; J4 2600 °/s |
| Controlador / lenguaje | DX100 / INFORM III | IRC5 / RAPID | Integrado en el brazo / SPEL+ |
| Alimentación | 1,5 kVA | Según controlador IRC5 | 100–240 V AC, 660 VA |
| Protección | Ver hoja de datos | IP67 | IP20 |
| Aplicaciones típicas | Soldadura por arco, manipulación, atención de máquinas, dosificado | Ensamble, soldadura, limpieza y rociado, atención de máquinas, desbarbado | *Pick and place*, ensamble ligero, atornillado, dosificado, inspección |

El MH6 ofrece el mayor alcance, el IRB 140 combina 6 GDL con protección IP67 en un tamaño compacto, y el T3-401S tiene la mejor repetibilidad y rapidez para movimientos de tomar y dejar en un plano. Trasladar huevos en una cubeta horizontal solo requiere posición (x, y, z) y giro sobre la vertical, es decir, 4 GDL, por lo que se usa el SCARA.

## 2. Home del T3-401S

El T3-401S tiene encoders absolutos. **Home** es una pose de referencia definida por el usuario y expresada en pulsos. En el robot del laboratorio el Home está configurado con **J1 = 90° (204800 pulsos)**, con el primer eslabón apuntando hacia +Y. Los pulsos de J2, J3 y J4 se leen en el Administrador de robot (*Read Current Position*) estando en Home.

El robot trabaja dentro de una caja, por lo que el programa parte de Home y termina en Home, y la cubeta se coloca cerca del robot.

**Dónde se ve o se cambia:** Robot Manager, pestaña de configuración de *Home*. En el código solo aparece la instrucción `Home`.

## 3. Jog

1. Conectar el PC por USB, abrir RC+ 7.0 y conectar al controlador (o usar un controlador virtual).
2. Verificar el paro de emergencia y que el área esté despejada.
3. Abrir **Robot Manager** con **F6** y encender motores (**Motor On**) desde el panel de control.
4. Entrar a la pestaña **Jog & Teach**.
5. Elegir el modo, la velocidad y la distancia.
6. Pulsar con el ratón los botones de dirección: un clic equivale a un paso y mantener pulsado produce movimiento continuo. El botón activo cambia de color mientras el eje se mueve.

| Modo | Qué se mueve | Botones |
|---|---|---|
| **Joint** | Cada articulación por separado | ±J1, ±J2, ±J3, ±J4 |
| **World** | TCP respecto al marco base | traslación ±X, ±Y, ±Z · rotación ±U (sobre Z) |
| **Tool** | TCP respecto a los ejes de la herramienta | ±X, ±Y, ±Z, ±U de la herramienta |
| **Local** | Respecto a un marco de usuario (por ejemplo la cubeta) | ±X, ±Y, ±Z, ±U del marco local |
| **ECP** | Alrededor de un punto externo de control (opción) | según el ECP definido |

El SCARA solo rota alrededor de Z (U). Las rotaciones V (sobre Y) y W (sobre X) existen únicamente en robots de 6 ejes. El Jog se maneja con el ratón sobre la ventana y no depende de las teclas de dirección.

## 4. Niveles de velocidad

| Ajuste | Opciones | Cómo se cambia | Cómo se identifica |
|---|---|---|---|
| Velocidad de Jog | **Low** (por defecto) / **High** | selector *Speed* en Jog & Teach | opción marcada en la misma pestaña |
| Distancia de Jog | Continuous · Long · Medium · Short | grupo *Jog Distance* | opción marcada; el paso numérico aparece al lado |
| Potencia del motor | **Low** / High | `Power Low` / `Power High` o panel de control | indicador de potencia en el panel y en la barra de estado |
| Velocidad de programa | `Speed` (%), `Accel` (%), `SpeedS` (mm/s), `AccelS` (mm/s²) | instrucciones SPEL+ | consulta de `Speed` y `SpeedS` en la ventana de comandos |

El Jog se ejecuta siempre en baja potencia. La guía de RC+ publica, para un SCARA de la serie RS, Low = 10 mm/s y 2 °/s y High = 50 mm/s y 10 °/s; los valores dependen del modelo.

Distancias de Jog: Short de 0 a 10 (por defecto 0,1), Medium de 0 a 30 (1) y Long mayor que 0 hasta 180 (10), en mm o grados.

## 5. EPSON RC+ 7.0

**Función:** editor y compilador de SPEL+, gestión de proyectos, Robot Manager (Jog, puntos, Tool, Local, Pallet, Home), monitor de E/S, ventana de comandos, simulador 3D, depurador, configuración del controlador y opciones como visión.

**Comunicación con el robot:** en el T3 el controlador está dentro del manipulador. El PC se conecta por USB (o Ethernet) y RC+ actúa como entorno de desarrollo.

**Flujo desde el código hasta el movimiento:**

```mermaid
flowchart LR
    A[Código SPEL+ y puntos] --> B[Compilación en RC+]
    B --> C[Descarga al controlador por USB/Ethernet]
    C --> D[Intérprete de movimiento]
    D --> E[Planificador: perfil de velocidad e interpolación]
    E --> F[Cinemática inversa]
    F --> G[Servocontrol de cada eje con encoder]
    G -->|estado y posición| A
```

**Funcionamiento del conjunto en este laboratorio:** el PC envía `Main.prg` y `robot1.pts` al controlador del T3-401S. El intérprete SPEL+ ejecuta cada instrucción: las de movimiento pasan por el planificador y la cinemática inversa hasta los servos; `On 9` y `Off 9` activan la salida digital 9, que alimenta la válvula del gripper.

<p align="center"><img src="img/diagrama_sistema.png" alt="Diagrama del sistema: PC, controlador, manipulador y gripper de vacío" width="100%"></p>

## 6. RC+, RoboDK y RobotStudio

| Criterio | EPSON RC+ 7.0 | RoboDK | ABB RobotStudio |
|---|---|---|---|
| Alcance | Solo robots Epson | Multimarca | Solo robots ABB |
| Lenguaje | SPEL+ nativo | Python / posprocesadores (incluye SPEL+) | RAPID nativo |
| Fidelidad | Alta: es el entorno oficial | Depende del modelo y del posprocesador | Muy alta: controlador virtual con RobotWare |
| Conexión al robot real | Directa | Mediante programas generados o controladores | Directa con el controlador ABB |
| Ventajas | Teach, E/S, depuración y opciones Epson integradas | Una sola herramienta para muchas marcas, API sencilla | Programación offline y gemelo virtual muy completos |
| Limitaciones | Cerrado a una marca; Windows | Licencia; funciones específicas de marca limitadas | Cerrado a una marca; funciones avanzadas con licencia; Windows |
| Uso ideal | Puesta en marcha de este laboratorio | Comparar celdas y marcas, prototipos | Diseñar celdas ABB completas |

- **RC+ 7.0:** es el entorno con el que se programa y ejecuta el robot del laboratorio.
- **RoboDK:** permite simular y probar una rutina independientemente de la marca del robot.
- **RobotStudio:** simula robots ABB con un controlador virtual equivalente al físico.

## 7. Tipos de trayectoria

| Movimiento | EPSON RC+ (SPEL+) | RoboDK | RobotStudio (RAPID) |
|---|---|---|---|
| Punto a punto articular | `Go` | `MoveJ` | `MoveJ`, `MoveAbsJ` |
| Pórtico: subir, desplazar, bajar | `Jump` (`Arch`, `LimZ`), `Jump3` | se compone con varias instrucciones | se compone con `Offs` + `MoveL`/`MoveJ` |
| Lineal | `Move` | `MoveL` | `MoveL` |
| Circular | `Arc`, `Arc3` (punto medio y final) | `MoveC` | `MoveC`; `MoveCDO` con salida |
| Curva por varios puntos | `CVMove` (spline) | seguimiento de curvas | trayectorias generadas desde curvas |
| Mezcla entre tramos | `CP On` | redondeo (*rounding*) | datos de zona (`fine`, `z10`, …) |
| Relativo | `Go Here +X(10)`, `BMove`, `TMove` | transformaciones de pose | `Offs`, `RelTool` |

En la rutina se usa `Jump` para viajar entre alveolos sin arrastrar los huevos y `Move` para el tramo vertical final, lento y recto.

## 8. Gripper de vacío

<p align="center"><img src="img/esquema_ventosa.png" alt="Esquema neumático y eléctrico del gripper" width="95%"></p>

| Componente | Especificación |
|---|---|
| Ventosa | Fuelle de silicona, ø20 mm (1,5 pliegues), se adapta a la curva del cascarón |
| Generador de vacío | Eyector Venturi; vacío de trabajo −30 a −50 kPa |
| Válvula | 3/2 normalmente cerrada, solenoide 24 V DC, ≤ 2,4 W |
| Preparación de aire | FRL regulado a 0,4–0,5 MPa |
| Sensor (opcional) | Vacuostato a la entrada 8 |
| Acople | Soporte al eje ø16 mm del T3, con paso para el tubo ø6 |
| Protección | Diodo de rueda libre; relé si la bobina supera 100 mA |

**Verificación de fuerza** (huevo de 70 g, aceleración lateral 10 m/s², fricción 0,5, factor de seguridad 4):

$$F_{req} = m\left(g + \frac{a}{\mu}\right)S = 0{,}07\,(9{,}81+20)\,4 \approx 8{,}3\ \text{N}$$

$$F_{disp} = \Delta p \cdot A = 50\,000 \cdot \frac{\pi (0{,}020)^2}{4} \approx 15{,}7\ \text{N}$$

Con −30 kPa la fuerza disponible es 9,4 N, superior a la requerida.

| E/S | Pin del conector estándar | Uso |
|---|:--:|---|
| Salida 9 | 15 | Solenoide de la ventosa (`On 9` / `Off 9`) |
| Común salidas 8–11 | 14 | 0 V de la fuente (carga entre +24 V y el pin 15) |
| Entrada 8 (opcional) | ver manual | Vacuostato |

Las salidas 0–7 tienen funciones remotas asignadas por defecto, por eso se usa la salida 9. Las salidas son PhotoMOS sin protección contra cortocircuito, por lo que el cableado debe revisarse antes de energizar.

## 9. Recorrido de caballo

### 9.1 Tablero y posiciones iniciales

<p align="center"><img src="img/plano_planta.png" alt="Plano de planta" width="70%"></p>

Las celdas se numeran por filas: `celda = (fila − 1)·6 + columna`. La celda 1 corresponde a **P0**, la 6 a **P1** y la 25 a **P2**. En notación de ajedrez las columnas son **a–f** y las filas **1–5**. El huevo 1 (♘) parte de a1 (celda 1) y el huevo 2 (♞) de f5 (celda 30). En el robot se enseñan **P0 = a1, P1 = f1 y P2 = a5** (ver 9.5).

### 9.2 Lecturas del enunciado

El enunciado ("posicionar los huevos en todas las posiciones, uno y luego el otro") admite dos lecturas. Hay un programa para cada una:

| | Modo 1 | Modo 2 |
|---|---|---|
| Regla | Entre los dos huevos cubren las 30 celdas | Cada huevo pasa por las 30 celdas |
| Movimientos | 28 (el mínimo posible) | 58 (el mínimo posible) |
| Método | Camino hamiltoniano abierto de a1 a f5 partido en dos mitades | Ciclo hamiltoniano cerrado recorrido con desfase de 13 casillas |
| Choques | Ninguna celda se repite | Los huevos nunca coinciden por el desfase constante |
| Archivo | [`code/alternativa/Main_modo1.prg`](code/alternativa/Main_modo1.prg) | [`code/Main.prg`](code/Main.prg) |

El programa entregado es `code/Main.prg` (modo 2). Como cada huevo recorre las 30 celdas, también se cumple la lectura del modo 1.

<p align="center"><img src="img/rutas_caballo.png" alt="Rutas de caballo en ambos modos" width="100%"></p>

### Caminos generados

Las figuras se generan con `scripts/generar_lab3.py`. El número dentro de cada círculo es el paso en que el huevo llega a la celda (0 es la celda de salida) y la flecha indica el salto de caballo.

**Modo 1** (28 movimientos, cada huevo recorre 15 celdas):

<p align="center"><img src="img/recorrido_modo1_huevo1.png" alt="Modo 1, huevo 1" width="48%"> <img src="img/recorrido_modo1_huevo2.png" alt="Modo 1, huevo 2" width="48%"></p>
<p align="center"><img src="img/recorrido_modo1_ambos.png" alt="Modo 1, ambos huevos" width="70%"></p>

**Modo 2** (58 movimientos, cada huevo recorre las 30 celdas):

<p align="center"><img src="img/recorrido_huevo1.png" alt="Recorrido del huevo 1" width="48%"> <img src="img/recorrido_huevo2.png" alt="Recorrido del huevo 2" width="48%"></p>
<p align="center"><img src="img/recorrido_ambos.png" alt="Recorrido de ambos huevos" width="70%"></p>

**Planilla del modo 1** (♘ huevo 1, ♞ huevo 2):

```text
 1. ♘c2 ♞e3    6. ♘a5 ♞d3   11. ♘d5 ♞c3
 2. ♘e1 ♞f1    7. ♘b3 ♞f2   12. ♘f4 ♞b1
 3. ♘f3 ♞d2    8. ♘c1 ♞d1   13. ♘e2 ♞a3
 4. ♘e5 ♞e4    9. ♘a2 ♞b2   14. ♘d4 ♞b5
 5. ♘c4 ♞c5   10. ♘b4 ♞a4
```

**Ciclo del modo 2:** `a1 c2 e1 f3 e5 d3 f4 d5 b4 a2 c1 e2 d4 f5 e3 f1 d2 b1 a3 b5 c3 d1 f2 e4 c5 a4 b2 c4 a5 b3`. El huevo 1 parte de a1 y el huevo 2 de f5, 13 pasos adelante en el ciclo.

La lista completa en números de celda está en [docs/SECUENCIA_MOVIMIENTOS.md](docs/SECUENCIA_MOVIMIENTOS.md).

### 9.3 Diagramas de flujo

**Programa principal (`main`):**

<p align="center"><img src="img/flujograma.png" alt="Flujograma de main" width="60%"></p>

**Subrutina `Mover(desde, hasta)`:** cada llamada recoge un huevo en la celda de origen y lo deja en la de destino. Azul: movimiento; naranja: salida digital del vacío; gris: espera.

<p align="center"><img src="img/flujograma_mover.png" alt="Flujograma de Mover" width="85%"></p>

**Procedimiento de puesta en marcha y ejecución en el laboratorio:**

<p align="center"><img src="img/flujograma_operacion.png" alt="Flujograma de operación" width="55%"></p>

### 9.4 Código SPEL+

[`code/Main.prg`](code/Main.prg) (92 líneas) está generado por `scripts/generar_lab3.py` y tiene dos funciones.

| Función | Qué hace |
|---|---|
| `main` | `Motor On`, potencia baja, velocidad y aceleración, define el `Pallet` con P0, P1 y P2, va a Home, llama 58 veces a `Mover` y vuelve a Home |
| `Mover(desde, hasta)` | `Jump` sobre la celda de origen, baja en línea recta, `On 9`, espera, sube, `Jump` sobre la celda de destino, baja, `Off 9`, espera y sube |

**Encabezado y parámetros**

```basic
#define ALTO 30      ' mm que sube sobre la celda antes de bajar
#define ESPERA 0.5   ' s para formar o romper el vacio
```

| Constante | Valor | Uso |
|---|:--:|---|
| `ALTO` | 30 mm | altura sobre la celda a la que se viaja con `Jump` y a la que se sube después de recoger o soltar |
| `ESPERA` | 0,5 s | tiempo para que se forme el vacío antes de subir y para que se rompa antes de seguir |

**Función `main`**

```basic
Function main
    Motor On
    Power Low
    Speed 20
    Accel 20, 20
    Off 9
    Pallet 1, P0, P1, P2, 6, 5
    Home
    Call Mover(1, 9)    ' huevo 1
    Call Mover(30, 17)    ' huevo 2
    ...                  ' 58 llamadas en total, alternando huevo 1 y huevo 2
    Home
Fend
```

| Instrucción | Explicación |
|---|---|
| `Motor On` | energiza los motores |
| `Power Low` | potencia baja, para velocidad y fuerza reducidas |
| `Speed 20`, `Accel 20, 20` | 20 % de la velocidad y aceleración máximas en movimientos punto a punto |
| `Off 9` | asegura la ventosa apagada al empezar |
| `Pallet 1, P0, P1, P2, 6, 5` | define el pallet 1 de 6 columnas por 5 filas con tres puntos enseñados; `Pallet(1, n)` es el centro de la celda `n` |
| `Home` | lleva el robot a la posición Home al inicio y al final |
| `Call Mover(a, b)` | lleva el huevo de la celda `a` a la celda `b`; el comentario indica de qué huevo se trata |

**Función `Mover`**

```basic
Function Mover(desde As Integer, hasta As Integer)
    Jump Pallet(1, desde) +Z(ALTO)
    Move Pallet(1, desde)
    On 9
    Wait ESPERA
    Move Pallet(1, desde) +Z(ALTO)
    Jump Pallet(1, hasta) +Z(ALTO)
    Move Pallet(1, hasta)
    Off 9
    Wait ESPERA
    Move Pallet(1, hasta) +Z(ALTO)
Fend
```

| Línea | Explicación |
|---|---|
| `Jump Pallet(1, desde) +Z(ALTO)` | viaja hasta 30 mm por encima de la celda de origen (sube, se desplaza y baja), sin arrastrar los demás huevos |
| `Move Pallet(1, desde)` | baja en línea recta hasta tocar el huevo (Z enseñada en los puntos) |
| `On 9`, `Wait ESPERA` | activa el vacío y espera a que la ventosa selle |
| `Move Pallet(1, desde) +Z(ALTO)` | sube en línea recta con el huevo sujeto |
| `Jump Pallet(1, hasta) +Z(ALTO)` | viaja sobre la celda de destino, a 30 mm de altura |
| `Move Pallet(1, hasta)` | baja en línea recta hasta apoyar el huevo |
| `Off 9`, `Wait ESPERA` | rompe el vacío y espera a que el huevo quede libre |
| `Move Pallet(1, hasta) +Z(ALTO)` | sube sin el huevo |

<details>
<summary>Código completo de <code>code/Main.prg</code> (modo 2)</summary>

```basic
' Lab 3 - Epson T3-401S: dos huevos, recorrido de caballo, cada huevo recorre las 30 celdas (58 movimientos) en cubeta de 6 x 5
' Puntos (Robot Manager > Puntos, archivo robot1.pts):
'   P0 = centro de la celda 1 (esquina)   P1 = centro de la celda 6   P2 = centro de la celda 25
' Los tres con Z de toque (la ventosa apenas toca el huevo) y la misma mano (Hand).
' Las celdas se numeran de 1 a 30 por filas: Pallet(1, n).
' Salida de la ventosa: bit 9.   Inicio y fin: Home.

#define ALTO 30      ' mm que sube sobre la celda antes de bajar
#define ESPERA 0.5   ' s para formar o romper el vacio

Function main
    Motor On
    Power Low
    Speed 20
    Accel 20, 20
    Off 9
    Pallet 1, P0, P1, P2, 6, 5
    Home
    Call Mover(1, 9)    ' huevo 1
    Call Mover(30, 17)    ' huevo 2
    Call Mover(9, 5)    ' huevo 1
    Call Mover(17, 6)    ' huevo 2
    Call Mover(5, 18)    ' huevo 1
    Call Mover(6, 10)    ' huevo 2
    Call Mover(18, 29)    ' huevo 1
    Call Mover(10, 2)    ' huevo 2
    Call Mover(29, 16)    ' huevo 1
    Call Mover(2, 13)    ' huevo 2
    Call Mover(16, 24)    ' huevo 1
    Call Mover(13, 26)    ' huevo 2
    Call Mover(24, 28)    ' huevo 1
    Call Mover(26, 15)    ' huevo 2
    Call Mover(28, 20)    ' huevo 1
    Call Mover(15, 4)    ' huevo 2
    Call Mover(20, 7)    ' huevo 1
    Call Mover(4, 12)    ' huevo 2
    Call Mover(7, 3)    ' huevo 1
    Call Mover(12, 23)    ' huevo 2
    Call Mover(3, 11)    ' huevo 1
    Call Mover(23, 27)    ' huevo 2
    Call Mover(11, 22)    ' huevo 1
    Call Mover(27, 19)    ' huevo 2
    Call Mover(22, 30)    ' huevo 1
    Call Mover(19, 8)    ' huevo 2
    Call Mover(30, 17)    ' huevo 1
    Call Mover(8, 21)    ' huevo 2
    Call Mover(17, 6)    ' huevo 1
    Call Mover(21, 25)    ' huevo 2
    Call Mover(6, 10)    ' huevo 1
    Call Mover(25, 14)    ' huevo 2
    Call Mover(10, 2)    ' huevo 1
    Call Mover(14, 1)    ' huevo 2
    Call Mover(2, 13)    ' huevo 1
    Call Mover(1, 9)    ' huevo 2
    Call Mover(13, 26)    ' huevo 1
    Call Mover(9, 5)    ' huevo 2
    Call Mover(26, 15)    ' huevo 1
    Call Mover(5, 18)    ' huevo 2
    Call Mover(15, 4)    ' huevo 1
    Call Mover(18, 29)    ' huevo 2
    Call Mover(4, 12)    ' huevo 1
    Call Mover(29, 16)    ' huevo 2
    Call Mover(12, 23)    ' huevo 1
    Call Mover(16, 24)    ' huevo 2
    Call Mover(23, 27)    ' huevo 1
    Call Mover(24, 28)    ' huevo 2
    Call Mover(27, 19)    ' huevo 1
    Call Mover(28, 20)    ' huevo 2
    Call Mover(19, 8)    ' huevo 1
    Call Mover(20, 7)    ' huevo 2
    Call Mover(8, 21)    ' huevo 1
    Call Mover(7, 3)    ' huevo 2
    Call Mover(21, 25)    ' huevo 1
    Call Mover(3, 11)    ' huevo 2
    Call Mover(25, 14)    ' huevo 1
    Call Mover(11, 22)    ' huevo 2
    Home
Fend

' Lleva el huevo de la celda "desde" a la celda "hasta"
Function Mover(desde As Integer, hasta As Integer)
    Jump Pallet(1, desde) +Z(ALTO)
    Move Pallet(1, desde)
    On 9
    Wait ESPERA
    Move Pallet(1, desde) +Z(ALTO)
    Jump Pallet(1, hasta) +Z(ALTO)
    Move Pallet(1, hasta)
    Off 9
    Wait ESPERA
    Move Pallet(1, hasta) +Z(ALTO)
Fend
```

</details>

El modo 1 tiene la misma estructura con 28 llamadas a `Mover` y está en [`code/alternativa/Main_modo1.prg`](code/alternativa/Main_modo1.prg).

### 9.5 Puntos de la cubeta

Los puntos se enseñan en **Robot Manager, pestaña *Puntos* (archivo `robot1.pts`)**. El código no contiene coordenadas.

| Punto | Descripción | Celda |
|---|---|:--:|
| P0 (`Origen`) | centro del primer huevo, esquina | 1 |
| P1 (`PuntoX`) | centro de la celda al final de la fila de 6 | 6 |
| P2 (`PuntoY`) | centro de la celda al final de la columna de 5 | 25 |

- Los tres puntos tienen la misma mano (`Hand`, `Lefty`), la misma Z y la misma U.
- El `Pallet` se define en una línea del código, `Pallet 1, P0, P1, P2, 6, 5`. La pestaña *Pallets* del Administrador no se usa.
- Después de enseñar los puntos se pulsa **Guardar** para que el programa los cargue.

**Ajustes del montaje físico**

- La cubeta se desplazó aproximadamente **70 mm en el eje Y** respecto a la posición inicial de referencia. Con la posición original, el robot llegaba al límite de movimiento de la articulación 2 (*Arm reached the limit of motion range, Robot 1 Joint 2*) al alcanzar las celdas más alejadas del robot.
- Para que la ventosa selle sobre el huevo, la Z de toque de los tres puntos es de **−135 mm**.

### 9.6 Ejecución

1. Crear un proyecto en RC+ 7.0 para el T3-401S, copiar `Main.prg` y verificar que `robot1.pts` contiene P0, P1 y P2.
2. Compilar (**Ctrl+B**) y ejecutar (**F5**) primero en el simulador con esos puntos.
3. En el robot real, enseñar P0, P1 y P2 con Jog (sin girar U), guardar y ejecutar en vacío, sin huevos, en `Power Low`.
4. Ejecutar con los huevos y grabar.

## 10. Código Python: generación y verificación de rutas

El script [`scripts/generar_lab3.py`](scripts/generar_lab3.py) (requiere `numpy` y `matplotlib`) calcula las rutas, comprueba que cumplen las reglas y escribe los archivos del repositorio:

| Salida | Contenido |
|---|---|
| `code/Main.prg` y `code/alternativa/Main_modo1.prg` | programas SPEL+ con las llamadas a `Mover` |
| `docs/SECUENCIA_MOVIMIENTOS.md` | tabla de movimientos de ambos modos y alcance nominal de cada celda (J1 y J2) |
| `img/rutas_caballo.png`, `img/plano_planta.png` | rutas de los dos modos y plano de planta con la zona de alcance |
| `img/recorrido_*.png` | camino de cada huevo y de ambos, en los dos modos |

<p align="center"><img src="img/flujograma_python.png" alt="Flujograma del script generar_lab3.py" width="55%"></p>

### 10.1 Modelo del problema

Las 30 celdas se numeran por filas. Un salto de caballo mueve dos celdas en una dirección y una en la otra, y eso se comprueba con las diferencias de fila y de columna:

```python
def fila_col(i):
    return (i - 1) // COLS, (i - 1) % COLS


def es_caballo(a, b):
    (fa, ca), (fb, cb) = fila_col(a), fila_col(b)
    return sorted((abs(fa - fb), abs(ca - cb))) == [1, 2]
```

Con `es_caballo` se construye, para cada celda, la lista de celdas a las que puede saltar (`_VECINOS`). El tablero de 6 × 5 es un grafo con 30 nodos.

### 10.2 Búsqueda de caminos hamiltonianos

Un camino hamiltoniano visita cada celda exactamente una vez. La función usa búsqueda en profundidad con retroceso y la **heurística de Warnsdorff**: desde la celda actual se prueba primero el vecino con menos salidas libres, de modo que las celdas difíciles (esquinas y bordes) no queden aisladas al final.

```python
def hamiltoniano(inicio, fin=None, cerrado=False):
    """Búsqueda en profundidad con la heurística de Warnsdorff (menor grado primero)."""
    ruta, usados = [inicio], {inicio}

    def dfs():
        if len(ruta) == N:
            return inicio in vecinos(ruta[-1]) if cerrado else (fin is None or ruta[-1] == fin)
        cand = [v for v in vecinos(ruta[-1]) if v not in usados]
        cand.sort(key=lambda v: (sum(w not in usados for w in vecinos(v)), v))
        for v in cand:
            if v == fin and len(ruta) < N - 1:
                continue
            ruta.append(v)
            usados.add(v)
            if dfs():
                return True
            ruta.pop()
            usados.remove(v)
        return False

    return ruta if dfs() else None
```

Con `cerrado=True` la ruta debe terminar en una celda vecina de la inicial (ciclo). Con `cerrado=False` debe terminar en la celda `fin`.

<p align="center"><img src="img/flujograma_hamiltoniano.png" alt="Flujograma de la búsqueda hamiltoniana" width="75%"></p>

### 10.3 Construcción de los dos modos

```python
@lru_cache(maxsize=1)
def planes():
    abierto = hamiltoniano(CELDA_H1, fin=CELDA_H2)
    cerrado = hamiltoniano(CELDA_H1, cerrado=True)
    assert abierto and cerrado
    ruta_a = abierto[: N // 2]
    ruta_b = abierto[N // 2:][::-1]
    return ruta_a, ruta_b, cerrado, cerrado.index(CELDA_H2)
```

- **Camino abierto** de la celda 1 a la 30: la primera mitad (15 celdas) es la ruta del huevo 1 en el modo 1 y la segunda mitad, recorrida al revés, es la del huevo 2. Entre los dos cubren las 30 celdas y ninguna se repite.
- **Ciclo cerrado** desde la celda 1: en el modo 2 el huevo 1 empieza en el índice 0 y el huevo 2 en el índice de la celda 30 (13). Los dos avanzan un paso por turno, por lo que mantienen siempre 13 casillas de diferencia y nunca coinciden. Como el ciclo pasa por las 30 celdas, cada huevo las recorre todas.

### 10.4 Simulación y verificación

```python
def simular(modo):
    """Devuelve la lista de movimientos (huevo, origen, destino) y verifica las reglas."""
    a, b, ciclo, idx2 = planes()
    movs, pos, visit = [], [CELDA_H1, CELDA_H2], [{CELDA_H1}, {CELDA_H2}]
    pasos = N // 2 - 1 if modo == 1 else N - 1
    for k in range(1, pasos + 1):
        for h in (0, 1):
            if modo == 1:
                destino = (a, b)[h][k]
            else:
                destino = ciclo[((0, idx2)[h] + k) % N]
            assert es_caballo(pos[h], destino), (k, h, pos[h], destino)
            assert destino != pos[1 - h], ("colision", k, h, destino)
            movs.append((h + 1, pos[h], destino))
            pos[h] = destino
            visit[h].add(destino)
    return movs, visit
```

`simular` alterna un movimiento del huevo 1 y uno del huevo 2 y, en cada paso, comprueba con `assert` que el destino es un salto de caballo válido y que no es la celda donde está el otro huevo. Si alguna regla falla, el script se detiene. Al terminar, imprime el número de movimientos y las celdas visitadas:

```text
modo 1: 28 mov, visitas 15/15, union 30
modo 2: 58 mov, visitas 30/30, union 30
```

Los 28 y 58 movimientos son el mínimo posible: 14 turnos de dos huevos para cubrir 30 celdas entre ambos (modo 1) y 29 turnos para que cada uno recorra las 30 (modo 2).

### 10.5 Funciones restantes

| Función | Qué hace |
|---|---|
| `llamadas(modo)` | convierte la lista de movimientos en líneas `Call Mover(origen, destino)` |
| `escribir_spel()` | rellena la plantilla SPEL+ y escribe `Main.prg` (modo 2) y `Main_modo1.prg` (modo 1) |
| `xy_celda(i)` | coordenadas (x, y) en mm del centro de la celda `i` para el plano de referencia (paso de 48 mm) |
| `ik_scara(x, y)` | cinemática inversa del SCARA de dos eslabones (225 y 175 mm), mano Lefty, para obtener J1 y J2 |
| `tabla_alcance()` | calcula J1 y J2 de las 30 celdas y comprueba que están dentro de los límites del robot |
| `escribir_secuencia()` | escribe `docs/SECUENCIA_MOVIMIENTOS.md` |
| `figuras()` | dibuja las rutas de ambos modos y el plano de planta |
| `figuras_huevos(modo)` | dibuja el camino de cada huevo y el de ambos |

El plano de planta y la tabla de alcance usan coordenadas de referencia de la cubeta (centro en (0, 270) mm y paso de 48 mm). Las posiciones reales las define lo enseñado en P0, P1 y P2.

`scripts/esquema_ventosa.py` dibuja el esquema neumático y eléctrico del gripper (`img/esquema_ventosa.png`) con `matplotlib`: cajas para los componentes y líneas de color para el aire (azul), el vacío (morado) y la señal eléctrica (rojo).

## 11. Videos y evidencias

Todos los videos comienzan con la introducción oficial de LabSIR ([video de la intro](https://drive.google.com/file/d/1wSxw7m7n5hXOtkc8C0H0lLAxTx3BqQSe/view?usp=sharing)).

**Video de evidencia en YouTube**

<p align="center"><a href="ENLACE_YOUTUBE"><img src="img/video_youtube.png" alt="Video de evidencia del laboratorio 3" width="70%"></a></p>

Enlace: ENLACE_YOUTUBE

| Evidencia | Enlace |
|---|---|
| Simulación en RC+ 7.0 (trayectoria completa) | |
| Ejecución física en el T3-401S | |
| Gripper levantando un huevo | |

## Estructura del repositorio

```text
├── README.md
├── code/Main.prg                  ← programa SPEL+ (modo 2); alternativa/ contiene el modo 1
├── docs/GUIA_SOLUCION.md          ← explicación paso a paso
├── docs/SECUENCIA_MOVIMIENTOS.md  ← planilla completa y verificación de alcance
├── docs/*.dot                     ← fuentes de los diagramas de flujo (Graphviz)
├── img/                           ← plano, rutas, recorridos, diagramas de flujo y esquema del gripper
├── scripts/                       ← generan y verifican rutas, código y figuras
└── videos/                        ← enlaces de evidencias
```

Para regenerar las rutas y el código: `python3 scripts/generar_lab3.py` (requiere `numpy` y `matplotlib`).

## Referencias

1. Seiko Epson, [*T Series Manipulator Manual*](https://files.support.epson.com/far/docs/epson_t-series_robot_manual_(r10).pdf).
2. Seiko Epson, [*EPSON RC+ 7.0 Guía del usuario*](https://files.support.epson.com/far/docs/epson_rc_pl_70_users_guide_spanish_cpd60416_(v75r1).pdf).
3. Seiko Epson, *EPSON RC+ 7.0 SPEL+ Language Reference* (incluida en la ayuda de RC+).
4. ABB, *Product specification IRB 140*; Yaskawa, hoja de datos *Motoman MH6*.
5. A. J. Schwenk, "Which rectangular chessboards have a knight's tour?", *Mathematics Magazine*, 64(5), 1991.
