# INA_Strech_WS: Pequeños Muralistas (ROS 2 Humble)

El Stretch 3 pinta en un pizarrón lo que decide un niño con parálisis cerebral. El niño elige con un switch o un joystick, el robot pinta lo que confirmó, y cada sesión deja datos para seguir su autonomía y su motricidad fina. Funciona en simulación (MuJoCo, con el modelo oficial de `hello-robot/stretch_mujoco`) y en el robot real, y se maneja desde una página web: la **estación**.

**Cómo probarlo, paso a paso, en simulación y en el robot: [PRUEBAS.md](PRUEBAS.md)** (al final, la sección 6 tiene los comandos rápidos).

![Estación, vista operador: interacción, robot en vivo, dibujo, sesión y registro](docs/estacion_operador.png)

## Clonar en otra máquina

`build/`, `install/`, `log/`, `.venv/` y `datos/` no van en el repo. El modelo del Stretch viene como submódulo.

```bash
git clone --recurse-submodules https://github.com/GorgeLop07/INA_Strech_WS.git
cd INA_Strech_WS
python3 -m venv --system-site-packages .venv
.venv/bin/pip install 'mujoco==3.2.6' 'numpy<2' 'opencv-python-headless==4.10.0.84'
sudo apt install ros-humble-joy python3-scipy python3-tk
source entorno.sh && mbuild
```

`entorno.sh` y `mbuild` son solo para la laptop. En el robot se compila con `colcon build --symlink-install --packages-ignore muralistas_sim`, sin `entorno.sh` (esconde `stretch_body`).

## La idea

**Modo de interacción**: cómo controla el niño. Lo sugiere la calibración y lo revisa la terapeuta.

| Modo | Para quién | Se mueve con | Confirma con |
|---|---|---|---|
| **S** | Solo controla un switch | Barrido: las opciones se iluminan una por una | El switch |
| **J1** | Una mano que no puede soltar el joystick | Joystick | Dejarlo quieto `t_quieto` (se llena un anillo) |
| **J2** | Una mano: joystick y luego switch | Joystick | Soltar el joystick y presionar el switch |
| **J3** | Las dos manos | Joystick en una mano | El switch en la otra |

**Nivel de asistencia** (alta, media, baja): cuánta ayuda da el sistema. Filtro del cursor, velocidad, imán hacia la plantilla, `t_quieto` y velocidad del robot en S. Lo fija la calibración y cambia con la regla de progresión.

**Modos de juego:**
- **Figuras** (solo S): figuras preestablecidas (línea, ola, círculo, zigzag, puntos, sol) en una cuadrícula de 4 × 3 casillas de 20 cm. Hay 4 peldaños: causa-efecto, elegir figura, componer y copiar un diseño.
- **Libre**: en S, una flecha gira y el robot pinta en esa dirección hasta que el niño presiona. Con joystick, el niño elige *levantado* o *pegado*, traza un **fantasma** en la pantalla y lo confirma; el robot se desplaza o pinta.
- **Rehabilitación**: plantillas por etapa (0 línea, 1 cuadrado, 2 círculo, 3 casa) de 40 cm. En S el niño detiene el trazo en cada esquina; con joystick traza encima de la plantilla. Cada intento se califica con estrellas.

El robot nunca sigue la mano en directo: solo pinta lo que el niño confirmó, suavizado y a velocidad segura. El marcador es uno solo, azul.

## El pizarrón

Es el cristal del Lab 345, configurado en `config/mural.yaml`. Todo lo demás (percepción, simulación, planeación, control, pantallas y barrido de la cabeza) sale de ahí.

- **6 ArUco** (DICT_4X4_50, cuadro negro de 15.5 cm): las 4 esquinas y el centro de abajo y de arriba. El ID 0 va abajo a la izquierda y el orden es antihorario. Los de abajo empiezan a 21.5 cm del piso y los de arriba terminan a 118 cm. El "pizarrón" del código es el rectángulo con sus centros a 10 cm de cada borde: 2.095 × 1.01 m, con el borde de abajo a 0.1925 m.
- **Zona de trabajo:** 80 × 60 cm, a la derecha de la junta del cristal: de 109.5 a 189.5 cm desde el borde izquierdo y de 39.75 a 99.75 cm del piso.
- **Robot:** paralelo al pizarrón, con la pared a su derecha, frente a la junta y a 75 cm de la pared (`scan.wall_distance`).
- `generar_arucos` imprime los marcadores con su posición. Si el pizarrón cambia, PRUEBAS.md (sección 3) dice qué medir y qué cambiar.

## Cómo correrlo

**Con la estación web (recomendado):**

```bash
ros2 launch muralistas_bringup estacion.launch.py      # y abrir http://localhost:8080
```

- **Vista operador:** la interacción, el robot en 3D en vivo (sus piezas reales, frente al pizarrón con la tinta), el dibujo en 2D, la sesión, el registro y la salida del launch.
- **Arrancar una sesión desde la página:** en Sesión se elige simulación o robot real, un perfil o una configuración para pruebas, y se le da Iniciar. Arranca la simulación, o la parte de la laptop del robot real (la del robot, con el driver y la cámara, se lanza en sus terminales).
- **Vista niño:** la interacción a pantalla completa, su dibujo y un SWITCH grande que funciona con el dedo. Se abre en una tablet con `http://<ip de la laptop>:8080/?vista=nino`. Para volver al operador: mantener presionado "⚙ Operador" 1.5 s, o Shift+O.

| Modo S | Joystick |
|---|---|
| ![Vista niño, modo S](docs/estacion_nino_s.png) | ![Vista niño, joystick](docs/estacion_nino_joystick.png) |

**Con la terminal** (con las pantallas de Tk):

```bash
source entorno.sh                     # ROS 2 + .venv + lo compilado
mbuild                                # compila (colcon con el Python del .venv); después: source entorno.sh
ros2 launch muralistas_bringup calibracion.launch.py user_id:=nino_01 mando:=teclado
ros2 launch muralistas_bringup sim_mural.launch.py                                   # S, figuras
ros2 launch muralistas_bringup sim_mural.launch.py modo:=rehabilitacion              # S, parar en la esquina
ros2 launch muralistas_bringup sim_mural.launch.py interaccion:=J2 modo:=libre       # fantasma con teclado
ros2 launch muralistas_bringup sim_mural.launch.py interaccion:=J1 modo:=rehabilitacion asistencia:=alta
ros2 launch muralistas_bringup sim_mural.launch.py perfil:=datos/perfil_nino_01_<fecha>.yaml
```

**Argumentos:** `perfil`, `interaccion` (S, J1, J2, J3), `modo` (figuras, libre, rehabilitacion), `nivel` (peldaño 1 a 4 de figuras), `asistencia`, `etapa`, `mando` (`teclado` en simulación, `pro_controller` en el robot), `ui`, `viewer`, `rviz`, `board_frame`, `auto_startup`. Para el robot real se usa `real_mural.launch.py parte:=robot|laptop|todo`.

**Al arrancar (~40 s)** el robot:
1. se pone en su pose inicial;
2. baja el elevador (para que el brazo no tape los marcadores de abajo) y barre la cabeza en 3 poses, calculadas con `config/mural.yaml`, para ubicar los 6 ArUco;
3. calibra la punta del marcador con la nube 3D (una calibración con más de 5 mm de dispersión se descarta y se usa la última buena);
4. queda "listo". La interacción no empieza hasta entonces.

**Antes de cada trazo** la cabeza mira una columna de ArUco y el pizarrón se recoloca a lo largo de la pared con lo visto en los últimos 2 s (2 ArUco o más): si la base patinó en el trazo anterior, el siguiente empieza bien. Mira la columna más cercana, salvo que el trazo empiece a menos de 25 cm de sus marcadores (la pinza los tapa); si en 3 s no ve 2 ArUco, prueba otra columna. La profundidad y el giro se quedan los del barrido. La muñeca se endereza si se desvió.

**Teclas** (en la estación y en las pantallas de Tk): espacio = switch, n = segundo switch, a = elige el adulto, p o Esc = PARO, r = reanudar. Con `mando:=teclado`: flechas = joystick, espacio = switch (ZR), Enter = confirmar, Retroceso = borrar.

**Mando:** Nintendo Switch Pro Controller por USB, mapeado en `config/mandos/pro_controller.yaml`: joystick izquierdo = cursor, A = confirmar, B = borrar, ZR = switch, + = paro de respaldo.

**Seguridad:** el robot real pinta a 2.5 cm/s con rampa al arrancar y frenar (en simulación, 5 cm/s) y se desplaza a 10 cm/s, muy por debajo de los 250 mm/s de velocidad reducida de ISO 10218. El marcador se apoya 3 mm y se levanta solo si pasa 10 s apoyado sin moverse. El paro principal es el botón del robot.

## Qué se mide

Todo queda en `datos/` (ver abajo). Las fórmulas están en `muralistas_common/metrics.py`.

### Autonomía (todos los modos)

| Métrica | Qué es |
|---|---|
| **% de decisiones propias** | Decisiones del niño / (niño + adulto + automáticas). Una decisión es cada elección: figura, fila, casilla, dirección, levantado o pegado, confirmar o borrar un fantasma |
| **Tiempo de respuesta** | De la pregunta a la elección, por decisión |
| **Vueltas del barrido** (S) | Cuántas veces pasó el barrido por todas las opciones antes de elegir |

### Desempeño en rehabilitación

**Con joystick** (sobre el trazo del niño, el cursor sin imán, al confirmar y antes de que el robot pinte; no mide al robot ni la tinta):

| Métrica | Qué es |
|---|---|
| **Error** | Distancia media del trazo a la plantilla (m) |
| **Cobertura** | Fracción de la plantilla con el trazo a menos de 3 cm por cada 30 cm de plantilla (4 cm en la de 40 cm) |
| **Estrellas** | ★ cobertura ≥ 80%, ★★ además error ≤ 2 cm, ★★★ error ≤ 1 cm (por cada 30 cm de plantilla) |
| **Duración** | Del inicio del trazo a la confirmación |

**Con switch (S):** error absoluto al parar en cada esquina, tramos terminados (cobertura), tiempos de reacción y de elección, direcciones equivocadas y veces que no paró. Estrellas: error de paro ≤ 3, 2 o 1 cm por cada 30 cm de plantilla.

### Suavidad del movimiento (joystick)

Sobre la deflexión cruda del joystick (la mano del niño, no el cursor ni el robot), a 50 Hz en el fantasma y 100 Hz en el registro, con un pasabajas de 8 Hz.

| Métrica | Qué es | Un movimiento ideal (mínimo jerk) |
|---|---|---|
| **LDLJ** | Jerk adimensional en logaritmo, versión de velocidad (Balasubramanian et al. 2015). No depende del tamaño ni de la duración de un movimiento | ≈ −5.3; más negativo = menos suave |
| **SPARC** | Longitud de arco del espectro de la velocidad (Balasubramanian et al. 2015). Menos sensible al ruido | ≈ −1.4; más negativo = menos suave |
| **MSJ** | Promedio del jerk al cuadrado. Crece con el tamaño y baja mucho con la duración: solo como suplementaria | Sin valor de referencia |

Las tres están definidas para **un movimiento**, de quieto a quieto. Por eso cada intento se parte en movimientos por la velocidad de la deflexión (empujar y soltar son movimientos distintos; sostener el joystick y las pausas no cuentan) y se reporta la mediana, cuántos movimientos hubo y los valores de cada uno. Calculadas sobre el intento entero medían sobre todo la duración. Con teclado (todo o nada) no se calculan y el intento queda marcado `teclado`.

### Progresión

8 intentos por decisión. Con 5 de los últimos 8 en ★★ o más, baja la asistencia (alta → media → baja); ya en baja, sube la etapa con asistencia alta. Con 3 intentos seguidos de cobertura menor a 50%, sube la asistencia.

### Calibración del niño (C1 a C7)

| Prueba | Qué se mide | Qué parámetro sale |
|---|---|---|
| **C1 Switch** (10 luces) | Reacción (mediana, percentil 90), tiempo presionado, rebotes, fallas | Periodo del barrido, tiempo de aceptación y retardo del filtro del switch |
| **C2 Reposo** (10 s quieto) | Deriva y temblor del joystick | Zona muerta |
| **C3 Alcance** (8 direcciones × 2) | Alcance por dirección, si se queda atorado, suavidad por movimiento | Ganancias por dirección; decide J1 |
| **C4 Círculo** | Error contra el radio y suavidad | Influye en la asistencia |
| **C5 Dos manos** | Sostener el joystick y presionar el switch con la otra mano | Decide J2 o J3 |
| **C6** | Con C1–C5: modo de interacción y asistencia inicial (y la comparación con el MACS, si se da) | `perfil_<usuario>_<fecha>.yaml` |
| **C7** | Filtro One Euro del cursor: `min_cutoff` según el temblor y `beta` según la suavidad | Va en el mismo perfil |

Los umbrales son los iniciales de la planeación: faltan validarlos en el piloto con la terapeuta.

### El robot en cada sesión

`punta_*.csv` guarda a 10 Hz dónde está la punta en el pizarrón, a qué distancia (negativa = la manda dentro del pizarrón), el estado del control, la extensión y el esfuerzo del brazo y del elevador, y la muñeca. Sirve para ver si aplasta el marcador, si no llega o si la muñeca se desvía. `/perception/board` da cuántos ArUco se ven y la corrección de la deriva de la base.

### Lo que todavía no se mide (o se mide con límites)

- **La precisión del robot:** falta comparar la punta registrada contra el trazo pedido, y la tinta real con la cámara.
- **C4** compara contra el radio del círculo, no contra el punto que se mueve: dejar el joystick fijo en el radio da error cero.
- **Saltarse C2** cuenta como temblor cero, y **"confiable" de C1** no cambia la decisión del modo.
- **Los registros hechos con teclado** sirven para probar el flujo, no para medir.

## Registro de cada sesión (`datos/`)

| Archivo | Qué guarda |
|---|---|
| `decisiones_<usuario>_<fecha>.csv` | Cada decisión, su fuente (niño, adulto, automática), su tiempo de respuesta y las vueltas del barrido |
| `intentos_<usuario>_<fecha>.csv` | Cada intento de rehabilitación: estrellas, error, cobertura, duración, LDLJ, SPARC, MSJ, cambio de progresión; en `detalle`, si fue joystick o teclado, cuántos movimientos y los valores de cada uno (S: errores de paro y tiempos) |
| `joystick_<usuario>_<fecha>.csv` | Joystick crudo y filtrado, cursor y botones a 100 Hz |
| `trazos_<usuario>_<fecha>.jsonl` | Cada fantasma confirmado: el crudo, el mostrado (con imán) y su calificación |
| `punta_<usuario>_<fecha>.csv` | La punta del marcador, su distancia al pizarrón, el estado del control, el brazo, el elevador y la muñeca (10 Hz) |
| `progreso_<usuario>_<fecha>.yaml` | Etapa y asistencia sugeridas para la siguiente sesión |
| `calibracion_<usuario>_<fecha>.json`, `perfil_<usuario>_<fecha>.yaml` | Todo lo medido en C1 a C5 y el perfil sugerido |
| `punta_calibrada.yaml` (robot) | La última calibración buena de la punta del marcador |

`ros2 run muralistas_hri recalcular_intentos` recalcula las métricas de los intentos guardados con las fórmulas actuales (a partir de `joystick_*.csv` y `trazos_*.jsonl`) y escribe `datos/recalculo/` sin tocar los originales.

## Paquetes

| Paquete | Qué hace |
|---|---|
| `muralistas_interfaces` | Mensajes, servicios y acciones (`StrokeRequest`, `ScanState`, `GhostState`, `Attempt`, `Board`, `Decision`, `DrawStroke`, `CalibrateTool`, `SetBrushColor`) |
| `muralistas_common` | Sin ROS: pizarrón y zona de trabajo (`layout`), barrido de la cabeza, figuras, plantillas, métricas (suavidad por movimiento, calificación, progresión), niveles de asistencia |
| `muralistas_sim` | MuJoCo: Stretch 3, pared, pizarrón con 6 ArUco, pincel con resorte y tinta. Expone las mismas interfaces que el driver real |
| `muralistas_perception` | Nube 3D de la cabeza; pose del pizarrón con los ArUco (barrido completo + corrección a lo largo de la pared con lo visto recientemente); segmentación del marcador por color (verde en sim, azul en el robot) y calibración de la punta; `generar_arucos` para imprimirlos |
| `muralistas_planning` | Figura + casilla, tramo libre (con largo y velocidad) o fantasma (simplificar, redondear, remuestrear) → trazos en el pizarrón |
| `muralistas_control` | Trazos → base + elevador + brazo con rampa; acercar, apoyar, pintar, levantar, desplazarse sin pintar; muñeca derecha; recolocar el pizarrón antes de apoyar; levantar solo tras 10 s quieto; paro; arranque. `prueba_articulaciones`, `pinza` y `teleop_base` para el robot real |
| `muralistas_hri` | Filtro del switch, menú de barrido (S), entrada del joystick, fantasma (J1, J2, J3), pantallas de Tk, calibración C1 a C7, registro y `recalcular_intentos` |
| `muralistas_web` | Estación: servidor web y WebSocket (sin dependencias nuevas), robot 3D con las mallas de stretch_mujoco y MuJoCo para la cinemática, vista operador y vista niño, sesiones desde la página |
| `muralistas_bringup` | Launch (`sim_mural`, `real_mural`, `estacion`, `calibracion`, `joystick`), `config/` (pizarrón, simulación, control, percepción, robot real), `config/perfiles/` (uno por niño) y `config/mandos/` |

**Flujo:** switch o joystick → `hri` → `planning` → `control` → simulador o driver del robot. La percepción da la pose del pizarrón y la punta calibrada; la estación muestra todo y arranca las sesiones.

![Escena en MuJoCo: el Stretch frente al cristal con los 6 ArUco y la zona de trabajo](docs/mujoco_escena.png)

## Pruebas unitarias

```bash
source entorno.sh && python3 -m pytest -q src/*/test
```

80 pruebas: filtros del joystick, métricas (incluida la suavidad por movimiento y la cobertura), plantillas, pizarrón y barrido de la cabeza, menú de barrido, fantasma (J1, J2, rehabilitación, teclado), calibración, estimación del pizarrón (deriva, correcciones descartadas), planeación, mapeo cartesiano y rampas, y la estación (WebSocket, sesiones, modelo 3D).

## Decisiones técnicas (para no tropezar de nuevo)

- **El lidar de la simulación está apagado** (`physics.lidar: false`): costaba 28 veces más que el resto de la física.
- **Las imágenes se arman con `array.array('B', ...)`.** Asignar `bytes` a `Image.data` en Humble valida byte por byte (~50 ms por imagen).
- **El papel simulado es solo visual** y la punta toca la pared; como caja de colisión la punta quedaba atrapada (~60 N en vez de ~2 N).
- **El elevador y el brazo simulados llevan un lazo** de prealimentación de velocidad más integral, que imita a los motores reales.
- **Los argumentos del launch van en un YAML con el nombre del nodo** (y los parámetros con punto, anidados). Un diccionario se pasa como `/**` y pierde contra el perfil.
- **Ningún campo de mensaje se llama `template`**: es palabra reservada de C++ y rompe la compilación de las interfaces.
- **El driver real pide trayectorias de 2 puntos o más,** con el primero en la posición actual, y rechaza las que pasan 0.15 m/s de media en el elevador.
- **Las imágenes crudas de la cámara no salen del robot:** a 1280×720 saturan la red y tiran el SSH. La percepción corre en el robot; desde la laptop se ve la comprimida.
- **Al cerrar, el control no espera más de 2 s** a los callbacks atorados (esperando a un driver que ya no está), y "Detener" en la estación espera a todo el grupo de procesos: antes, Ctrl+C dejaba al control vivo y había que matarlo a mano.
- **La estación limpia la TF al arrancar cada sesión:** el reloj de la simulación vuelve a 0 y la TF vieja dibujaba al robot donde estaba antes.
