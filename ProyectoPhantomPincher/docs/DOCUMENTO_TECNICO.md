# Documento técnico — estación 2 (Pincher P2)

*Versión de diseño. Los apartados marcados **[medir]** se completan con datos de laboratorio.*

## 1. Alcance

P2 toma piezas clasificadas de cuatro cunas, las deposita en un nido de transferencia en el orden de
la receta y coordina el uso de esa zona con el Epson T3. Entradas, salidas y estados se detallan en
`07_hmi_integracion`.

![Flujo de línea](../img/flujo_linea.png)

## 2. Arquitectura de software

```mermaid
flowchart LR
  HMI -->|/linea/orden| N[estacion2_p2]
  E1[Estación 1] -->|/linea/e1/lote| N
  N <-->|solicitud / respuesta| P[puente_epson] <-->|TCP| EP[Epson RC+]
  N -->|/pincher/command| C{{Gazebo o pincher_controller}}
  C -->|/joint_states| N
  N -->|estado, alarma, kit, registro CSV| HMI
```

La lógica (`secuencia`, `cinematica`, `trayectoria`, `celda`) no importa ROS: recibe un objeto
*robot* y un objeto *línea*, por lo que se prueba con dobles. El nodo solo adapta esos dos objetos.

El nodo habla con el robot por la interfaz de `pincher_control` (guía 06), que es **la misma en
Gazebo y en el robot real**:

| Interfaz | Uso |
|---|---|
| `/pincher/command` (`sensor_msgs/JointState`, rad) | Posiciones objetivo a 50 Hz; el brazo y la pinza van en mensajes separados |
| `/joint_states` | Posición medida; verifica cada tramo y detecta la pieza en la pinza |
| `/pincher/profile_velocity` (`std_msgs/UInt32`) | Velocidad del servo; solo se publica si `velocidad_servo` > 0 |

En Gazebo, `pincher_gazebo` ofrece esos mismos tópicos y servicios; cambiar de simulación a robot real
no modifica `pincher_p2`. Consecuencias del diseño:

- **No hay verificación de colisiones en línea** (no pasa por MoveIt). Se compensa con puestos
  fijos validados, trayectos siempre a través de `espera`, altura mínima comprobada y pruebas.
- El controlador no informa cuándo llegó: cada tramo se confirma comparando `/joint_states` con el
  objetivo (`tolerancia_q_rad`).
- Las órdenes de movimiento se envían en tramos de 0,5 s, que es la latencia máxima de un STOP.

## 3. Cinemática

### 3.1 Modelo (el mismo del xacro de `pincher_description` y de `pincher_lab5`)

Origen en el centro de la base; d1 = 89,45 mm; brazo superior L2 = 105,8 mm (31,5 mm de
desplazamiento y 101 mm de altura), inclinado β = 72,68° con q2 = 0; antebrazo L3 = 101 mm; L4 = 119 mm
hasta el TCP (marco `gripper_bar`). Con q = 0 el TCP está en (251,5 ; 0 ; 190,5) mm.

| i | θ (DH clásico) | d | a | α |
|---|---|---|---|---|
| 1 | q1 | d1 | 0 | −90° |
| 2 | q2 − β | 0 | L2 | 0 |
| 3 | q3 + β | 0 | L3 | 0 |
| 4 | q4 | 0 | L4 | 0 |

Positivo en q2, q3 y q4 = el brazo baja. La inclinación de la herramienta es
ψ = q2 + q3 + q4 (0 horizontal, +90° apuntando hacia abajo). En la estación se usa φ = 90° + ψ, así
que φ = 180° es «pinza hacia abajo».

### 3.2 Directa

Con θ₂ = β − q2, θ₃ = −(q2 + q3) y ψ = q2 + q3 + q4:

$$r = L_2\cos\theta_2 + L_3\cos\theta_3 + L_4\cos\psi,\qquad
z = d_1 + L_2\sin\theta_2 + L_3\sin\theta_3 - L_4\sin\psi$$
$$x = r\cos q_1,\qquad y = r\sin q_1$$

### 3.3 Inversa (desacoplo de la muñeca)

$$q_1=\operatorname{atan2}(y,x),\qquad r=\sqrt{x^2+y^2},\qquad \psi=\varphi-90^\circ$$
$$r_w=r-L_4\cos\psi,\qquad z_w=z+L_4\sin\psi,\qquad d=\sqrt{r_w^2+(z_w-d_1)^2}$$
$$\theta_2=\operatorname{atan2}(z_w-d_1,\;r_w)\pm\arccos\frac{L_2^2+d^2-L_3^2}{2L_2 d}$$
$$\theta_3=\operatorname{atan2}(z_w-z_e,\;r_w-r_e),\quad q_2=\beta-\theta_2,\quad q_3=-\theta_3-q_2,\quad q_4=\psi-q_2-q_3$$

donde (r_e, z_e) es la posición del codo. Hay dos soluciones (codo arriba y abajo); se descartan las
que salen de los límites articulares (q1 ±120°, q2, q3, q4 ±100°, los de `pincher_lab5/config/limites.yaml`)
y se elige la de codo arriba más cercana a la posición actual. La cinemática de este módulo
coincide con la de `pincher_lab5` (diferencia máxima 1·10⁻¹⁶ m en 3000 posturas aleatorias).

### 3.4 Alcance y singularidades

El centro de la muñeca debe quedar entre |L2 − L3| y L2 + L3 = 206,8 mm del eje del hombro. En los
puestos con la herramienta hacia abajo está a unos 165 mm: lejos de la extensión total. La
restricción que manda es el **límite de muñeca de ±100°**: con la herramienta vertical, q4 ≈ 70°–93°
en los puestos y sube con la altura, por lo que el radio de trabajo es de 125 mm y la aproximación de
30 mm (con 65 mm la muñeca superaría los 100°).

## 4. Trayectorias

- Entre puestos: interpolación articular con perfil quíntico
  s(τ) = 10τ³ − 15τ⁴ + 6τ⁵ (velocidad y aceleración nulas en los extremos). Como la velocidad
  máxima es 1,875·Δq/T, se toma T = 1,875·Δq_max/0,7 rad/s.
- Bajada y subida: recta del TCP a unos 40 mm/s pico, con inversa en cada muestra (0,1 s).
- Ningún punto de codo, muñeca o TCP puede bajar de z = 30 mm.
- El nodo interpola linealmente entre muestras y publica a 50 Hz.

Poses y márgenes: [TABLA_POSES.md](TABLA_POSES.md). El margen mínimo a los límites articulares es
7,4° con entrega acostada y 6,3° con entrega vertical (en ambos casos es la muñeca).

![Alzado](../img/alzado_poses.png)

## 5. Herramienta y útil

### 5.1 Pinza

| Aspecto | Dato |
|---|---|
| Tipo | Pinza paralela del Pincher (AX-12A o XL430 según el robot) |
| Articulación | `gripper` (rad): más grande = más abierta |
| Posición de cada dedo | −0,0265 − 0,008·`gripper` (m), con límites de −0,015 a −0,040 m (URDF) |
| Ancho de piezas | tubo 21,3 mm (nominal Pavco ½″); accesorios ≈27 mm **[medir]** |
| Masa | tubo de 60 mm ≈13 g (218 g/m); accesorios **[medir]** |

Valor de `gripper` en el que los dedos tocan una pieza de ancho *w*: cada dedo queda a
*w*/2 + `desfase_dedo_m` del eje, de modo que
`gripper` = (*w*/2 + desfase − 0,0265)/0,008. El desfase (espesor del dedo hasta el origen de su
articulación) es **[medir]**; el valor inicial es 10 mm. Con ese desfase el agarre del accesorio de 27 mm
queda en −0,375 rad (−0,525 rad con el apriete) y el de abrir en +1,20 rad.

**Fuerza necesaria.** Con dos dedos y rozamiento μ: 2μF ≥ S·m(g + a). Con m = 35 g, a = 1 m/s²,
μ = 0,3 (supuesto) y S = 2 resulta F ≥ 1,3 N por dedo. Medir con dinamómetro o por ensayo de
deslizamiento; una cinta de caucho en los dedos aumenta μ.

**Detección de pieza.** Se ordena `apriete_rad` (0,15 rad ≈ 1,2 mm por dedo) menos que el contacto. Si
los dedos medidos quedan ≥ `umbral_pieza_rad` (0,05 rad) por encima de la orden, hay pieza. Ambos
valores son iniciales. En Gazebo no hay piezas: el nodo finge el contacto con `simulacion:=true`.

### 5.2 Cuna en V y nido

![Plano de la cuna](../img/plano_cuna.png)

- V a 90°: centra cualquier diámetro entre 21 y 27 mm sin ajuste.
- Apoyos solo en los extremos: deja 28 mm libres para dedos de 23 mm.
- Altura del apoyo ≈18 mm sobre `world` (17,4 tubo, 18,6 accesorio).
- El codo necesita probarse: se sostiene sobre un brazo corto y el otro puede volcarlo. Si ocurre,
  añadir una pared lateral o un tope, comprobando que no estorbe a los dedos.
- `nido_vertical.stl`: anillo para el tubo parado (opcional).

Fabricación sugerida: PLA, capa 0,2 mm, 3 perímetros, sin soportes. **[fotos y medidas]**

## 6. Estados, protocolo y fallas

![Estados](../img/estados.png)
![Flujo de la estación](../img/flujo_estacion2.png)
![Intercambio con el Epson](../img/protocolo.png)

| Alarma | Disparo | Recuperación |
|---|---|---|
| `RECETA_INVALIDA` | Receta desconocida | RESET, corregir |
| `MATERIAL_FALTANTE` | Sin lote o inventario insuficiente | RESET, reponer, lote nuevo |
| `PICK_FALLIDO` | Sin pieza tras 1 reintento, o perdida en el trayecto | Retirar pieza, revisar cuna |
| `TRANSFERENCIA_BLOQUEADA` | Plazo vencido o `FALLA` del Epson (incluye útil ocupado y orientación errónea) | Vaciar la zona, revisar Epson |
| `PERDIDA_REFERENCIA` | Sin `joint_states`, objetivo no alcanzado, trayectoria no válida | Revisar robot y calibración |
| `PARADA` | STOP | Verificar condición segura |

Tras cualquier falla: vaciar zona y pinza → reponer cunas → `RESET --seguro` → `HOME` → lote nuevo →
`START`. El kit se repite desde el principio; **no hay reanudación a mitad de kit** (decisión
deliberada: la posición de las piezas deja de ser confiable). Antes de `HOME`, el operador comprueba
que el camino desde donde quedó el brazo esté libre; si no, llevarlo a mano con torque apagado.

## 7. Seguridad

| Riesgo | Sev. | Medida implementada | Medida de laboratorio pendiente |
|---|---|---|---|
| Choque P2–Epson en la zona | Alta | Solicitud/LIBRE, `espera` fuera de la zona, un intercambio a la vez | Verificar físicamente que `espera` queda fuera del alcance del Epson |
| Persona al alcance del Epson | Alta | — | Resguardo, paro de emergencia y permisos del RC+ según el laboratorio |
| Pieza que cae o sale despedida | Media | Detección en la pinza, parada | Velocidad baja, gafas |
| Brazo cae al quitar torque | Media | — | No poner manos ni objetos frágiles debajo |
| Atrapamiento en la pinza | Baja | STOP | No intervenir sin parar |
| Sobrecalentamiento del servo | Baja | — | Vigilar temperatura |
| Comandos ajenos en la red | Media | Puente TCP acepta una IP fija (`ip_epson`) | Red aislada y `ROS_DOMAIN_ID` propio; los tópicos no tienen autenticación |

Los mensajes de software **no sustituyen** un paro de emergencia cableado ni certifican operación
colaborativa.

## 8. Plan de pruebas y métricas

Ver `09_pruebas_resultados`. Las metas se declaran antes de medir.

## 9. Limitaciones

- Sin ejecución todavía en ROS 2, Gazebo ni robot; solo se probó la lógica con pytest.
- Dimensiones, masas, alturas y ángulos nominales.
- Sin visión propia: confía en el lote de la estación 1 y en que cada pieza está en su cuna.
- No detecta la orientación: la garantizan el útil y la verificación del lado Epson.
- La entrega vertical solo aplica a tubos de 54 mm o más.

## Referencias

1. Enunciado «Clasificación y ensamblaje colaborativo de tuberías de PVC», LabSIR UNAL, 2026-II.
2. Guía 06 del curso, `pincher_control` y `pincher_description` (PhantomX Pincher X100, ROS 2 Lyrical).
3. J. J. Craig, *Introduction to Robotics: Mechanics and Control*, Pearson.
4. M. W. Spong, S. Hutchinson, M. Vidyasagar, *Robot Modeling and Control*, Wiley.
5. Epson, *TCP/IP Commands*, <https://download.epson.biz/robots/us/data/html/UsersGuide/en/150/150-010/150-010-030.html>.
