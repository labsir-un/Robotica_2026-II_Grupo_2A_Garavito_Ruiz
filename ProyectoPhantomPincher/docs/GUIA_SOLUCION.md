# Guía de solución — estación 2 (Pincher P2)

## Qué hay que lograr

Con un lote ya clasificado y una receta, P2 entrega al Epson cada pieza, **en el orden de la receta y
con una orientación conocida**, sin que los dos robots ocupen a la vez la zona compartida, y avisa
`KIT_LISTO` al terminar. Debe detectar fallas, detenerse y recuperarse de forma controlada.

## La idea clave: el Pincher no tiene giro de muñeca

Con 4 grados de libertad (base, hombro, codo, muñeca) se controla `x, y, z` e inclinación φ. **No**
se puede girar la pinza sobre su eje. De ahí salen las tres reglas del diseño:

1. Toda pieza se presenta con su **plano de simetría radial** (apuntando al eje de la base); así
   los dedos, que cierran en dirección tangencial, siempre ven un ancho igual al diámetro.
2. El cambio de orientación en planta es automático: `Δrumbo = q1(entrega) − q1(entrada)`.
3. El único giro adicional posible es φ: pasar de 180° a 90° **para un tubo acostado radialmente**
   (puesto `transferencia_vertical`).

| Pieza | Cómo va en su cuna |
|---|---|
| Tubo (L = 60 mm) | Acostado, eje radial |
| Unión | Acostada, eje radial |
| Codo | Un brazo acostado radial, el otro hacia arriba, en el extremo que defina la receta |
| Tee | Tramo recto radial, derivación hacia arriba |

Acordar con las estaciones 1, 2 (Epson) y 3 hacia dónde mira cada boca; dibujarlo en el útil
(chavetas o topes, para que no se pueda poner al revés).

## Plan de trabajo en orden

Cada paso termina con un criterio verificable. No pase al siguiente sin cumplirlo.

| # | Actividad | Listo cuando… |
|---|---|---|
| 1 | Acordar la interfaz con Epson, HMI, E1 y E3 (`07_hmi_integracion`) | Todos aceptan mensajes, plazos, transporte y la sujeción que usará el Epson |
| 2 | Crear `proyecto_ws`, compilar y correr las pruebas | 72 pruebas de `pincher_p2` en verde y `colcon build` sin errores |
| 3 | Simulación completa de C0, E1, E2, E3 en Gazebo | Las cuatro llegan a `DONE`; STOP y falla del Epson llegan a `FAULT` |
| 4 | Medir piezas (≥5 por tipo): diámetro, largo, masa | Tabla en `09_pruebas_resultados`; YAML actualizado |
| 5 | Ajustar e imprimir cunas (`scripts/generar_cad.py`) | Las piezas asientan sin juego y los dedos no tocan |
| 6 | Imprimir la plantilla A3 al 100 % y fijar las cunas | La regla impresa mide 100 mm; cunas atornilladas |
| 7 | Calibrar pinza y verificar articulaciones (Dynamixel Wizard y guía 06) | `home` real coincide con Gazebo y RViz; sentido de `gripper` verificado |
| 8 | Calibrar puestos: robot sin pieza, a velocidad baja, 20 mm por encima | Corregidos `radio`, `azimut`, `z` hasta error ≤2 mm |
| 9 | Ensayos aislados de agarre (20 por tipo) | Meta declarada antes de probar; umbral de pinza ajustado |
| 10 | Prueba de carga y temperatura (10 min continuos) | Temperatura del servo de pinza estable y por debajo de 60 °C (criterio propuesto) |
| 11 | Integración en seco con el Epson (sin piezas) | 10 intercambios sin solapar la zona |
| 12 | Ciclos con piezas: ≥10 por receta, manual y automático | CSV analizado, fallas explicadas |
| 13 | Línea completa y video | Una receta de punta a punta, intervenciones contadas |

## Cómo calibrar un puesto (paso 8)

1. Ponga `altura_aprox: 0.030` (el máximo con el límite de muñeca de ±100°) y sustituya temporalmente la receta por una sola pieza.
2. Verifique en RViz; luego ejecute en el robot con la mano en el interruptor.
3. Error radial → cambie `radio`; lateral → `azimut` (1° ≈ 2,2 mm a 125 mm); vertical → `z`.
4. El brazo cede por gravedad: es normal que haga falta subir `z` unos milímetros. Anote la
   corrección aplicada: es parte de la evidencia.

## Problemas probables

| Síntoma | Causa | Acción |
|---|---|---|
| `PERDIDA_REFERENCIA: no alcanzó el objetivo` | Error de servo mayor que `tolerancia_q_rad` | Revisar carga y alimentación; medir el error antes de subir la tolerancia |
| `PERDIDA_REFERENCIA: no llegan /joint_states` | Bringup caído o puerto | Revisar `/dev/ttyUSB0`, permisos (grupo `dialout`) y que `pincher_system.launch.py` esté activo |
| `PICK_FALLIDO` con la pieza sujeta | Umbral alto, ancho o `desfase_dedo_m` mal medidos | Comparar `/joint_states` de `gripper` cerrando vacío y con pieza |
| Pieza marcada como sujeta sin estarlo | Umbral bajo | Subir `umbral_pieza_rad` |
| La pinza se calienta | Apriete excesivo (servo en bloqueo) | Bajar `apriete_rad` a 0,10 y descansar entre ciclos |
| Movimiento a saltos | Espera entre tramos | Subir `trozo_s` (aumenta la latencia de STOP) |
| `TRANSFERENCIA_BLOQUEADA` | Epson no respondió a tiempo | Ver el puente TCP y `timeout_epson_s` |

## Preguntas para el docente y los otros grupos

1. ¿Longitud de los tubos por receta? (Aquí se supuso 60 mm; con más largo hay que revisar la
   placa y las cunas.)
2. ¿Quién entrega las piezas a las cunas de P2: P1, el ABB o una persona? (Si es manual, se cuenta
   como intervención.)
3. ¿Con qué sujeta el Epson? Una ventosa sobre PVC cilíndrico de 21 mm es difícil; puede requerir
   pinza o una ventosa pequeña de fuelle. Eso condiciona el nido de transferencia.
4. ¿Cómo verifica el Epson o un sensor la orientación antes de enviar `COLOCADA`?
5. ¿Qué plataforma tendrá la HMI común?
