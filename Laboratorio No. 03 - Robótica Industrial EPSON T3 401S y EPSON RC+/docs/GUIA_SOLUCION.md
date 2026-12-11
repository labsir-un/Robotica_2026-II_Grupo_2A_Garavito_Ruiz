# Guía de solución · Laboratorio 3 (EPSON T3-401S)

David Felipe Ruiz Reyes · Marbel Alexandra Garavito Cordero

## 0. Qué piden y dónde queda resuelto

| Requisito del enunciado | Dónde está | Qué falta hacer en el laboratorio |
|---|---|---|
| Cuadro comparativo MH6, IRB140, T3 | README §1 | Contrastar con las hojas de datos entregadas por el curso |
| Configuraciones Home del T3 | README §2 | Leer y fotografiar los pulsos de Home (J1 = 90°) |
| Movimientos manuales | README §3 | Practicar y tomar capturas |
| Niveles de velocidad | README §4 | Anotar las velocidades reales del T3 y capturar pantalla |
| Funciones y comunicación de RC+ 7.0 | README §5 | Capturar la ventana de conexión |
| Comparación RC+ / RoboDK / RobotStudio | README §6 | Ajustar la opinión personal |
| Tipos de trayectoria | README §7 | Ejecutar la demostración de §4 de esta guía |
| Diseño del gripper y E/S | README §8 | Verificar componentes disponibles y cableado |
| Flujograma | README §9.3 | — |
| Plano de planta y posiciones iniciales | README §9.1 | Medir la ubicación real |
| Código en el repositorio | `code/Main.prg` | Compilar en RC+ 7.0 |
| Videos con intro LabSIR | `videos/` | Grabar |
| Repositorio GitHub | — | Crearlo y **cada integrante entrega la URL** en Moodle |

> **Alcance de la verificación hecha:** las rutas, la ausencia de choques y el alcance nominal se comprobaron con `scripts/generar_lab3.py`. El código SPEL+ se escribió según la referencia del lenguaje, pero **no se ha compilado en RC+ 7.0** ni probado en el robot.

## 1. Orden de trabajo

1. **Antes del laboratorio:** instalar RC+ 7.0, compilar el programa con controlador virtual, corregir cualquier error de compilación, grabar la simulación, reunir los componentes del gripper.
2. **Sesión 1 (robot):** seguridad, Home, Jog en los cuatro ejes y en World/Tool, velocidades, capturas.
3. **Sesión 2 (gripper):** cablear la válvula, probar `On 9` / `Off 9` desde el monitor de E/S, ensayo de sujeción.
4. **Sesión 3 (rutina):** enseñar P0–P2, ensayo en seco, ensayo con huevos, video.
5. **Cierre:** subir enlaces y fotos, revisar que el README se vea bien en GitHub.

## 2. Cinemática mínima para entender el recorrido

Para un SCARA con eslabones L1 = 225 mm y L2 = 175 mm:

$$x = L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2),\qquad y = L_1\sin\theta_1 + L_2\sin(\theta_1+\theta_2)$$

Elevando al cuadrado y sumando:

$$\cos\theta_2 = \frac{x^2+y^2-L_1^2-L_2^2}{2L_1L_2},\qquad \theta_1 = \operatorname{atan2}(y,x) - \operatorname{atan2}(L_2\sin\theta_2,\; L_1+L_2\cos\theta_2)$$

El signo de θ2 elige la configuración de mano (`/R` o `/L`). El radio mínimo ocurre con |θ2| = 141°:

$$r_{min}=\sqrt{L_1^2+L_2^2+2L_1L_2\cos 141^\circ}\approx 141{,}6\ \text{mm}$$

Con la cubeta de referencia de la sección 3, los centros de las 30 celdas quedan entre r = 176 mm y r = 385 mm, dentro del área de trabajo (141,6 a 400 mm). La tabla celda por celda está en `SECUENCIA_MOVIMIENTOS.md`.

## 3. Montaje de la cubeta

El robot está en una caja y parte de **Home** (J1 = 90°, brazo hacia +Y), así que la cubeta va delante de él, dentro de la caja.

1. Colocar la cubeta con el lado de 6 celdas paralelo al eje X, centrada en X. Fijarla con cinta o topes.
2. En Jog & Teach (modo World, velocidad Low) llevar la ventosa al centro de la celda 1, bajar hasta que **apenas toque** el huevo y guardar como **P0**. No girar U: en modo World se mantiene igual que en Home.
3. Repetir en la celda 6 (**P1**) y en la celda 25 (**P2**).
4. Pulsar **Guardar**. Comprobar sin huevos, en la Command Window, una línea a la vez:

```vb
Motor On
Power Low
Speed 10
Pallet 1, P0, P1, P2, 6, 5
Jump Pallet(1, 30) +Z(30)
Home
```

El robot debe quedar 30 mm sobre la celda 30. Si queda desviado, la cubeta no es rectangular entre esos puntos o hay un punto mal enseñado.

### Qué enseñar en cada punto

Los nombres son libres (el código usa solo los números 0, 1 y 2). Se pueden dejar `Origen`, `PuntoX` y `PuntoY`.

| Nº | Nombre | Qué centro es | X | Y | Z | U | Hand |
|--:|---|---|--:|--:|---|---|---|
| 0 | Origen | celda 1 (esquina de la fila 1) | −120 | 174 | a enseñar | el de Home | la misma en los tres |
| 1 | PuntoX | celda 6 (final de la fila de 6) | 120 | 174 | la misma que P0 | el mismo | la misma |
| 2 | PuntoY | celda 25 (final de la columna de 5) | −120 | 366 | la misma que P0 | el mismo | la misma |

X e Y son una **referencia** calculada para una cubeta de 30 huevos con 48 mm entre centros (columnas y filas), centrada en X = 0, Y = 270. No hace falta escribirlas: se enseñan con el robot (Jog & Teach) y esos números sirven para comprobar que quedó razonable (±10 mm). Si la cubeta mide otra cosa, mandan los valores medidos.

- **Z**: la que da la ventosa apenas tocando el huevo. Misma en los tres si la cubeta está plana. Con el robot del manager, Z = −120 sirve de punto de partida.
- **U**: no se toca. Si en Home J4 = 0, entonces U = J1 + J2 + J4 = 90. Con la ventosa el sentido no importa, solo que sea igual en los tres puntos.
- **Hand**: la misma en los tres. La mano del codo no cambia el alcance (r = 176 a 385 mm en ambas), solo hacia qué lado queda el codo:

| Mano | J1 en las 30 celdas | J2 | Dónde queda el codo en las celdas cercanas a la base |
|---|---|---|---|
| Lefty | 86° a 172° | −130° a −32° | a la izquierda (X negativo), hasta unos 225 mm del eje |
| Righty | 8° a 94° | 32° a 130° | a la derecha (X positivo), hasta unos 225 mm del eje |

Home es J1 = 90°, así que ambas se alejan unos 90° de Home. Se elige la mano cuyo lado tenga más espacio libre en la caja; si ambos lados están libres, Lefty, que es la que ya traían los puntos.

Hay dos puntos delicados: las celdas cercanas a la base (J2 llega a −130°, el límite es ±141°) y las más lejanas (r = 385 mm, el límite es 400). Si al enseñar P0 o P2 el robot dice que no alcanza, hay que **mover toda la cubeta** 10 a 20 mm en Y, no cambiar el código. La cubeta cabe con unos 10° y 15 mm de holgura.

### Alturas

El T3 mide Z hacia arriba con 0 en la parte superior. La Z de P0–P2 es la altura a la que la ventosa toca el huevo.

- `Jump` sube hasta Z = 0, se desplaza y baja. Para que el huevo cargado pase por encima del otro, la Z de toque debe ser menor que menos el alto del huevo más un margen (con un huevo de unos 60 mm, cerca de −70 o menor).
- `ALTO` (30 mm) es solo el tramo recto final sobre la celda.
- No se usa `LimZ`: al encender motores queda en 0, que es lo que se necesita.

### Ajustes en la práctica

| Síntoma | Qué hacer |
|---|---|
| No toca o no sella al tomar | Reenseñar P0, P1 y P2 un poco más abajo |
| Presiona o aplasta el huevo | Reenseñar más arriba |
| Se lleva el huevo al subir | Aumentar `ESPERA` |
| Falla solo en algunas celdas | Reenseñar P0, P1 y P2 y revisar que la cubeta no se movió |

## 4. Demostración de tipos de trayectoria

Para el requisito de ejecutar y comparar trayectorias, crear esta función aparte (enseñar P10, P11, P12 en una zona **libre**, separados unos 80 mm):

```vb
Function DemoTrayectorias
    Motor On
    Power Low
    Speed 20
    Accel 20, 20
    SpeedS 80
    AccelS 300, 300
    Go P10                    ' articular punto a punto
    Move P11                  ' línea recta
    Arc P12, P10              ' arco que pasa por P12 y termina en P10
    Jump P11 LimZ 0           ' pórtico
    CP On
    Move P12 CP               ' paso continuo
    Move P10
    CP Off
Fend
```

Qué observar: la huella del TCP (curva en `Go`, recta en `Move`), el radio del arco, y que con `CP` el robot no se detiene en el punto intermedio (y lo redondea). En RoboDK y RobotStudio repetir los mismos tres puntos con `MoveJ`, `MoveL` y `MoveC`.

## 5. Por qué las rutas son correctas

- El caballo siempre cambia de color. La cubeta 6×5 tiene 15 casillas de cada color; a1 y f5 son de colores distintos, así que un camino de 29 saltos entre ellas es compatible.
- El camino se halló con búsqueda en profundidad y la heurística de **Warnsdorff** (visitar primero la casilla con menos salidas).
- **Modo 1, mínimo:** hay 28 celdas sin visitar y cada movimiento descubre a lo sumo una, luego se necesitan al menos 28. Se usan exactamente 28.
- **Modo 2, existencia:** un tablero 5×6 admite recorrido cerrado (teorema de Schwenk).
- **Modo 2, sin choques:** tras el paso k, ♘ está en el índice k y ♞ en k+13 (mod 30). Cuando ♘ avanza, ♞ está en k+12; cuando avanza ♞, ♘ está en k. Como 12 y 13 no son múltiplos de 30, nunca coinciden.
- **Modo 2, mínimo:** cada huevo debe descubrir 29 celdas: 58 movimientos.

## 6. Prueba del gripper

1. Con aire cortado, medir la resistencia de la bobina y calcular I = 24/R (< 100 mA).
2. Cablear: +24 V → bobina → pin 15; pin 14 → 0 V; diodo en antiparalelo (cátodo a +24 V).
3. Regular el aire a 0,4 MPa. En el monitor de E/S conmutar la salida 9.
4. Sostener un huevo 30 s a 20 mm de una superficie blanda; luego moverlo con `Speed 20`.
5. Subir velocidad solo si no hay deslizamiento. Registrar vacío mínimo que sujeta y multiplicarlo por un margen.

## 7. Problemas frecuentes

| Síntoma | Causa probable | Solución |
|---|---|---|
| Error de punto no definido en `Pallet` | P0, P1 o P2 vacíos o sin guardar en `robot1.pts` | Enseñar y pulsar Guardar |
| Error de fuera de rango en `Jump` | Cubeta lejos, o la mano del punto no es la del robot | Revisar plano y la columna Hand de P0–P2 |
| Error 4005: el punto actual está por encima de `LimZ` | Se ejecutó un `LimZ` negativo | No usar `LimZ`: `Motor On` lo deja en 0 |
| El huevo se cae | Fuga, presión baja, ventosa descentrada | Subir presión, reenseñar el centro, aumentar `ESPERA` |
| El huevo no se suelta | Vacío remanente | Aumentar `ESPERA` o añadir válvula de soplado |
| El robot choca un huevo | Z de toque muy alta (el huevo cargado roza al otro) | Bajar la Z de P0–P2 y repetir en seco |
| Motores no encienden | Paro o resguardo activo | Liberar, `Reset`, `Motor On` |

## 8. Preguntas probables de sustentación

1. **¿Por qué `Jump` y no `Go`?** `Go` interpola en articulaciones y podría arrastrar el otro huevo; `Jump` sube, desplaza y baja.
2. **¿Por qué `Move` para el último tramo?** Garantiza trayectoria vertical recta dentro del alveolo.
3. **¿Qué hace `Pallet`?** Calcula las 30 posiciones por interpolación desde 3 (o 4) puntos, compensando rotación e inclinación de la cubeta.
4. **¿Qué pasa si el destino está ocupado?** Nunca ocurre: el script que genera las llamadas comprueba antes que cada salto sea de caballo y que ningún huevo caiga sobre el otro.
5. **¿Cuántos GDL necesita la tarea?** Tres de posición; el giro U no es necesario para un objeto casi simétrico respecto a la vertical.
6. **¿Dónde está la singularidad del T3?** En θ2 = 0 (brazo estirado): det J = L1·L2·sin θ2.
