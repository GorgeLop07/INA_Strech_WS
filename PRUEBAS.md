# Cómo probarlo: simulación, robot real y siguientes pasos

Fecha: 15-nov-2026 (medidas del cristal del Lab 345 actualizadas el 16-nov). Esta guía cubre todo lo que se agregó siguiendo la planeación:
- pizarrón de cristal de 2.095 m de ancho con 6 ArUco de 15.5 cm (parametrizable) y zona de trabajo de 80 × 60 cm a la derecha de la junta del cristal;
- barrido de cabeza calculado con las medidas del pizarrón, con el brazo abajo para que no tape;
- marcador azul, sin colores;
- modos de interacción S, J1, J2 y J3 y niveles de asistencia;
- fantasma con ciclo levantado / pegado;
- rehabilitación con plantillas, imán, estrellas y progresión;
- calibración C1 a C7;
- registro de la sesión;
- launch del robot real;
- levantado automático del marcador.

**Estado de cada parte:**

| Parte | Estado |
|---|---|
| Pruebas unitarias | ✅ Pasan las 49 |
| Compilación | ✅ Compilan los 8 paquetes |
| Launch | ✅ Arman los nodos correctos en cada combinación (revisado sin lanzarlos) |
| Simulación, S1 (arranque con el pizarrón nuevo) | ✅ Pasó con 240 × 118 (15-nov, corrida de Jorge): 6 de 6 al primer barrido. ⏳ Falta repetirla con las medidas del cristal (2.095 × 1.01, 3 poses de barrido) |
| Simulación, S2 a S5 | ✅ Pasaron (15-nov) con el pizarrón de 1.5 × 1.0; conviene repetir S2 y S3 con la zona nueva (casillas de 20 cm, plantillas de 40 cm) |
| Simulación, S6 (J3 con el Pro Controller) y S7 (calibración) | ✅ Probadas a mano por Jorge (15-nov); salió un error en el retardo del switch, ya corregido |
| Pantallas nuevas (fantasma, calibración) | ✅ Abiertas en S4–S7 (capturas en `docs/`) |
| Robot real con estos cambios | ❌ No lo he corrido |

Por eso conviene seguir el orden de esta guía: primero la simulación y después el robot, paso por paso.

---

## 0. Antes de todo

```bash
cd ~/Documents/Heal_Then_Proyectos/ICORR/INA_Strech_WS
sudo apt install ros-humble-joy python3-scipy python3-tk     # si falta alguno
source entorno.sh && mbuild && source entorno.sh
PYTHONPATH=src/muralistas_common:src/muralistas_hri:src/muralistas_control:src/muralistas_planning:$PYTHONPATH python -m pytest -q src/*/test
```

**Qué esperar:** `49 passed`. Sale un aviso de SciPy sobre la versión de NumPy; no afecta.

---

## 1. Simulación (no necesita robot ni control)

Todos se lanzan con `ros2 launch muralistas_bringup sim_mural.launch.py ...`. En simulación el mando por defecto es el **teclado**. Cada prueba cierra con Ctrl+C **una sola vez**.

### S1. Arranque con el pizarrón nuevo

```bash
ros2 launch muralistas_bringup sim_mural.launch.py
```

**Qué esperar:**
- En MuJoCo, un pizarrón de 2.095 × 1.01 m con 6 ArUco de 15.5 cm (las 4 esquinas y el centro de abajo y de arriba), centrado frente al robot. Es el rectángulo que forman los ArUco del cristal (ver F1): los de abajo empiezan a 21.5 cm del piso y los de arriba terminan a 118 cm.
- La zona de trabajo (80 × 60 cm) queda a la derecha del centro, entre 0.3975 y 0.9975 m del piso, para no cruzar la junta del cristal.
- En el log del control: `Barrido de cabeza (pan, tilt): (-0.67, -0.42), (-1.57, -0.58), (-2.47, -0.42)`. Son 3 poses: izquierda, centro y derecha; cada una ve los ArUco de abajo y de arriba de esa columna.
- En unos 40 s el robot hace su pose inicial, **baja el elevador a 0.2 m** y recoge el brazo (para no tapar los ArUco de abajo), barre la cabeza por esas 3 poses y regresa el brazo a la pose de trabajo. Calibra el pincel y el estado queda en **"listo"**.
- La pantalla del barrido empieza en **"Elige una figura"**, sin pregunta de color.

**Para revisar en otra terminal:**

```bash
ros2 topic echo /perception/board --once
```

Debe salir `markers_used: 6` y `rms_error` de pocos milímetros. En el log: `Mural ubicado (6 de 6 marcadores)`.

**Resultado con 240 × 118 y 6 ArUco (15-nov, corrida de Jorge):**
- Barrido calculado: `(-0.60, -0.32), (-1.57, -0.93), (-1.57, -0.03), (-2.54, -0.32)`, con el elevador abajo.
- `Mural ubicado (6 de 6 marcadores)` al primer barrido, sin repetirlo. Arranque completo en 25 s.
- Punta calibrada con dispersión de 0.2 mm.

**Resultado con 1.5 × 1.0 y 6 ArUco (15-nov, corrida de Jorge, antes de bajar el brazo en el barrido):**
- Vio 5 de 6, repitió el barrido y arrancó con `Mural ubicado (5 de 6 marcadores)`.
- En la imagen de la cámara se vio la causa: con el elevador a 0.6 m (pose de trabajo), el brazo y el pincel quedan justo entre la cámara y el ArUco de abajo al centro. Como ese marcador está en la misma línea que el brazo, ninguna pose de cabeza lo destapa.
- Arreglo: durante el barrido el elevador baja a 0.2 m y el brazo se recoge (`scan_pose` en `config/control.yaml`). Así el brazo queda debajo de la línea de vista. Con eso salió 6 de 6 (resultado de arriba).

**Resultado con 4 ArUco (15-nov, antes del cambio a 6):**
- Arranque en 25 s; log `Mural ubicado (4 de 4 marcadores)`.
- Pizarrón a **3.5 mm y 0.03°** de la verdad de la simulación; error de ajuste 1.3 mm.
- Percepción a 4 cuadros/s; la pantalla pregunta "Elige una figura".

Para llegar ahí hubo que corregir dos cosas:
1. La verificación del plano (`check_plane`) usaba toda la pared y tardaba 3.5 s por cuadro, así que el barrido solo veía 2 marcadores. Ahora usa solo el pizarrón (máximo 3000 puntos, 0.18 s) y corre cada 2 s.
2. Reiniciar el pizarrón mientras se procesaba un cuadro tumbaba la percepción. Ahora hay un candado.

Además, el control espera a la percepción antes de barrir, se queda 1 s por pose y repite el barrido si no ve todos los marcadores del pizarrón (6 con `markers: seis`).

**Si ve menos de 6:**
- Mira la ventana "Cámara (ArUco y pincel)" de RViz mientras barre: se ve qué marcador no entra o qué lo tapa.
- Si no entra en la imagen, sube `scan.margin_deg` (más poses, más centradas) o corrige `scan.wall_distance`.
- Si lo tapa el brazo, baja `scan_pose`.
- Para seguir probando lo demás mientras tanto, lanza con `board_frame:=board_gt auto_startup:=false`.

### S2. Modo S, figuras y libre

```bash
ros2 launch muralistas_bringup sim_mural.launch.py nivel:=3
ros2 launch muralistas_bringup sim_mural.launch.py nivel:=2
ros2 launch muralistas_bringup sim_mural.launch.py modo:=libre
```

- **Peldaño 3:** figura, luego fila, luego columna. La figura se pinta en una casilla de 20 cm dentro de la zona de 80 × 60 cm.
- **Peldaño 2:** eliges la figura y la casilla se elige sola.
- **Libre:** fila y columna. Luego la flecha gira; espacio arranca el trazo y espacio lo detiene. "Levantar" termina.
    - Si dejas pasar más de 10 s eligiendo dirección, el marcador se levanta solo (en el log: `Pincel apoyado 10 s sin moverse`). El siguiente tramo lo vuelve a apoyar en el mismo lugar.

**Resultado (15-nov, con un "niño automático" que presiona el switch en `/hri/switch_raw` cuando se ilumina la opción):**

| Prueba | Resultado |
|---|---|
| Peldaño 3: círculo, fila 2, casilla 2 | 151/151 puntos de tinta dentro de la casilla; error medio 1.6 mm (máx. 4.6) contra lo planeado, incluido el error del pizarrón |
| Peldaño 2: sol y zigzag | Casillas automáticas (0,0) y (0,1), registradas como "auto"; sol 9/9 trazos, error 1.7 mm; zigzag error 1.4 mm |
| Libre: pincel a la casilla | A menos de 1 mm del centro |
| Libre: → 2 s y ↑ 1.5 s | 9.7 cm a −1° y 8.1 cm a 90° |
| Libre: 12 s sin elegir | Se levantó solo a los 10.6 s |
| Libre: ← después de levantarse | Volvió a apoyar a 0.2 cm de donde quedó |
| Levantar | Pincel arriba, regresa a "fila" |

Ojo: después de levantarse solo, el siguiente tramo tarda ~1.3 s en volver a apoyar antes de pintar.

### S3. Modo S, rehabilitación (detener en el momento justo)

```bash
ros2 launch muralistas_bringup sim_mural.launch.py modo:=rehabilitacion etapa:=1
```

**Qué esperar:**
1. "¡Presiona para empezar!" → espacio. El robot lleva el marcador al inicio del cuadrado (40 cm) y lo apoya.
2. La flecha gira. Si eliges una dirección equivocada, se registra y vuelve a girar. La correcta para el primer tramo es **→ derecha**.
3. El robot avanza a 3 cm/s (asistencia media): cada lado de 40 cm tarda unos 13 s. Presiona espacio cuando llegue a la esquina. El tramo se alarga 5 cm para que te puedas pasar.
4. Después de los 4 tramos levanta el marcador. En la línea de abajo se ve "Último intento: ★★ · error 1.4 cm" y arriba "Etapa 1 · Cuadrado · asistencia media · Tramo x de 4".
5. En `datos/intentos_nino_01_<fecha>.csv` aparece una fila por intento, con los errores de paro de cada tramo en la columna `detalle`.

**Progresión:** a los 8 intentos, si 5 tienen 2 estrellas o más, baja la asistencia (media → baja: el robot va a 5 cm/s). Ya en baja, sube a la etapa 2 (octágono) con asistencia alta.

**Resultado (15-nov, niño automático que para a propósito antes o después de la esquina):**

| Prueba | Resultado |
|---|---|
| Inicio | El pincel se apoya a 1 mm del inicio de la plantilla |
| Dirección equivocada (↑ en el primer tramo) | Se registra y vuelve a preguntar |
| Velocidad del robot (asistencia media) | 2.98 a 3.00 cm/s medida, contra 3 cm/s configurada |
| Paros buscados +1, −1, 0, +2 cm | Medidos +1.0, −1.1, −0.2, +1.8 cm → error medio 1.0 cm, ★★ |
| Paros buscados en la esquina | −0.2, −0.3, −0.2, −0.1 cm → ★★★ |
| Tramo sin parar | El robot llega al final del tramo alargado: +4.6 cm, cuenta como "no paró" y tramos completados 0.75 |
| Registro | `intentos_*.csv` con una fila por intento; errores por tramo, direcciones equivocadas, tiempos de reacción y de elección |

Se corrigió que el "tiempo de reacción" medía la espera del barrido. Ahora:
- **reacción** = desde que se ilumina la opción elegida hasta la presión;
- **elección** = desde la pregunta.

**Pendiente de decidir:** un intento con un tramo sin parar sacó ★★, porque el promedio de los 4 errores fue 1.2 cm. ¿Debería un "no paró" limitar el intento a ★?

### S4. Joystick J2, modo libre (con teclado)

```bash
ros2 launch muralistas_bringup sim_mural.launch.py interaccion:=J2 modo:=libre
```

Se abre **"Pequeños muralistas · joystick"** en lugar de la pantalla del barrido. Haz clic en ella para que reciba el teclado.

1. **Menú:** flecha → ilumina "Pegado" y flecha ← ilumina "Levantado". Espacio (el switch) elige.
2. **Trazo:** con las flechas el cursor amarillo traza el fantasma desde la punta roja.
    - Pegado se dibuja azul; levantado, punteado.
    - El cursor va como máximo a 18 cm/s y no sale de la zona.
3. **Confirmar:** espacio corto. El robot pinta (pegado) o solo se desplaza (levantado). En la pantalla, lo pintado se dibuja en azul siguiendo la punta real.
4. **Borrar:** Retroceso (B), o mantener espacio más de 1 s y soltar.
5. **Fantasma corto:** uno de menos de 3 cm no se confirma.

Después de pintar regresa al menú. Si eliges pegado otra vez y empiezas donde quedó la punta, el marcador no se levanta entre trazos.

**Resultado (15-nov, con un mando automático que publica `/joy` con el mapeo del Pro Controller):**

| Prueba | Resultado |
|---|---|
| Joystick → en el menú | Ilumina "pegado"; el switch lo elige y el cursor aparece en la punta |
| Fantasma de 1.4 cm | No se confirma (mínimo 3 cm) |
| Fantasma de 25 cm (→ y ↑) + switch corto | El robot lo pinta: tinta a 1.5 mm del fantasma (máx. 3.8 mm); 79 puntos simplificados a 27 |
| Levantado (joystick ←) | Se desplaza sin tinta y queda a 3 mm del final del fantasma |
| Presión larga (1.3 s) y botón B | Las dos borran el fantasma |
| Pantalla | Menú, fantasma, "El robot está pintando" y la tinta siguiendo la punta real (captura en `docs/pantalla_fantasma.png`) |

Se corrigieron tres cosas:
1. **El teclado como mando fallaba de inmediato.** Mandaba el eje como entero cuando no había teclas, ROS lo rechazaba y el ciclo que publica `/joy` se detenía.
2. **El menú levantado / pegado tapaba la parte de abajo del pizarrón.** Ahora va en su propia franja.
3. **En el menú, el cursor se movía con el joystick.** Ahora se queda en la punta.

No hay herramienta para mandar teclas a la ventana desde aquí: hay que probar las flechas a mano.

### S5. Joystick J1 en rehabilitación (confirmar quieto)

```bash
ros2 launch muralistas_bringup sim_mural.launch.py interaccion:=J1 modo:=rehabilitacion asistencia:=alta etapa:=0
```

1. El robot se desplaza al inicio de la línea. Aparece la plantilla gris punteada y el cursor en su inicio.
2. Recorre la línea con las flechas.
    - Con asistencia alta el imán es 0.5: el fantasma se ve jalado hacia la plantilla.
    - La calificación usa el trazo **sin** imán.
3. Suelta las flechas: un anillo verde se llena en **2 s** (t_quieto de asistencia alta). El cursor se pone verde y el robot espera 1 s; si te mueves en ese segundo, se cancela.
4. El robot pinta el fantasma y levanta. Arriba salen las estrellas y "error x cm · cobertura y%". Luego regresa al inicio para el siguiente intento.
5. Revisa `datos/trazos_nino_01_<fecha>.jsonl`: una línea por intento con el trazo crudo, el mostrado, LDLJ, SPARC y MSJ (por movimiento), cuántos movimientos y si fue `joystick` o `teclado`.

**Nota:** con el teclado las flechas son todo o nada, así que su suavidad no dice nada del niño: el intento sale marcado `teclado` y sin LDLJ, SPARC ni MSJ. Sirve para probar el flujo, no para medir.

**Resultado (15-nov, mando automático):**

| Prueba | Resultado |
|---|---|
| Inicio | El robot se desplaza al inicio de la línea; el cursor aparece ahí |
| Anillo de J1 (asistencia alta) | Se llena en 2.0–2.1 s |
| Retraso antes de arrancar | 1.03 s (medido con un proceso que solo escucha las etapas) |
| Moverse durante ese segundo | Cancela y regresa a trazar |
| Imán 0.5 | Un trazo desviado 2.3 cm se ve desviado 1.15 cm, pero la calificación usa el crudo: error 12.3 mm, cobertura 66%, 0 estrellas (con la tolerancia fija de 1.5 cm de antes del 21-nov) |
| Trazos cerca de la plantilla | Línea vertical: 2.1 mm, 100% → ★★★. Cuadrado (etapa 1): 3–4 mm, 100% → ★★★ |
| Tinta contra el fantasma | 1.9 mm |
| Plantilla siguiente | Alterna línea → línea vertical, y vuelve a empezar en su inicio |
| Registro | `intentos_*.csv` y `trazos_*.jsonl`, una fila por intento |
| Pantalla | Plantilla gris, fantasma azul, anillo verde, estrellas y puntaje (captura en `docs/pantalla_rehabilitacion.png`) |

Se corrigió que la plantilla se dibujaba encima de la tinta y la tapaba.

### S6. J3 con el Pro Controller en simulación

```bash
ros2 launch muralistas_bringup sim_mural.launch.py interaccion:=J3 modo:=libre mando:=pro_controller
```

Es igual que S4, pero con el control: el joystick izquierdo mueve, ZR es el switch, A confirma, B borra y + hace paro. Con `r` en la pantalla se reanuda.

### S7. Calibración (sin robot ni simulación)

```bash
ros2 launch muralistas_bringup calibracion.launch.py user_id:=prueba mando:=teclado
ros2 launch muralistas_bringup calibracion.launch.py user_id:=prueba macs:=3      # con el Pro Controller
```

Enter empieza cada prueba y `s` la salta:
- **C1:** presiona el switch (espacio o ZR) cuando se prenda la luz verde; son 10 luces.
- **C2:** 10 s sin mover el joystick.
- **C3:** 16 estrellas; empuja hacia cada una y suelta.
- **C4:** sigue el punto amarillo por 3 vueltas.
- **C5:** joystick a un lado y switch con la otra mano; 3 intentos.

**Qué esperar al final:** "Resultado: modo J2, asistencia media" (o el que salga), la razón, lo que sugiere MACS y las rutas a `datos/calibracion_prueba_<fecha>.json` y `datos/perfil_prueba_<fecha>.yaml`.

**Resultado (15-nov, Jorge con el Pro Controller):**
- C1: 10 de 10, reacción mediana 0.32 s.
- C2: temblor 0.0 (el control en reposo da valores exactos).
- C3: alcance de 0.80 a 0.89 en las 8 direcciones.
- C4: 24% de error.
- C5: 3 de 3, así que el modo sale J3, asistencia media. Con MACS 3 avisa que no coincide.
- El perfil generado funcionó con `sim_mural.launch.py perfil:=...`.

**Error encontrado y corregido:** el retardo del switch salió de 7.8 s. Se contaba como "rebote" la presión de la luz siguiente. Ahora un rebote es una segunda presión a menos de 0.5 s, y el retardo queda entre 0.3 y 1.0 s. Los perfiles generados antes de este arreglo traen `post_acceptance_delay` mal: hay que cambiarlo a 0.3 o calibrar de nuevo.

**Usar ese perfil:**

```bash
ros2 launch muralistas_bringup sim_mural.launch.py perfil:=datos/perfil_prueba_<fecha>.yaml
```

Ya trae la interacción, la asistencia, la zona muerta, las 8 ganancias, el filtro One Euro y el periodo del barrido.

### S8. Estación web (17-nov, sin robot)

Capturas: `docs/estacion_operador.png`, `docs/estacion_nino_s.png` y `docs/estacion_nino_joystick.png`.

La página nueva reemplaza a las pantallas de Tk. En la laptop:

```bash
ros2 launch muralistas_bringup estacion.launch.py
```

Abre `http://localhost:8080`. **Qué esperar:**
- **Vista operador:**
  - arriba, los chips de conexión, robot, pizarrón y marcador, más PARO y Reanudar;
  - tres paneles: Interacción, Robot en vivo (3D) y Dibujo;
  - abajo: Sesión, Registro y Salida.
- **Arrancar una sesión desde la página:** en Sesión, elige Simulación, un perfil o "Personalizado", interacción S y modo figuras, y dale Iniciar.
  - En Salida aparece el `ros2 launch ... ui:=false` y su log.
  - En unos 40 s el robot 3D se mueve igual que en MuJoCo: baja el elevador, barre la cabeza y queda en "listo".
  - En Interacción se ve el menú de barrido. Con espacio eliges, y la tinta aparece en Dibujo y en el 3D.
- **Vista niño:** botón "Vista niño". Pantalla clara con la pregunta grande, las opciones (la iluminada late), su dibujo a la derecha y el SWITCH grande, que también responde a espacio o a un toque. Para volver, mantén presionado el botón "⚙ Operador" (arriba a la derecha) 1.5 s: se llena una barra azul, y un toque corto solo muestra el aviso, para que el niño no salga por accidente. También sirve **Shift+O**, que cambia de vista en los dos sentidos.
- **Joystick con teclado:** interacción J2, modo libre, mando teclado. "teclado como mando" se activa solo: las flechas mueven el cursor y el espacio es el ZR.
- **Detener** cierra la sesión (Ctrl+C a todo el launch).
- **Sin simulación ni `parte:=robot`:** el robot 3D sale parado en su lugar nominal (frente a la junta, a 75 cm de la pared) y en reposo, con el aviso "Pizarrón sin ubicar" o "Sin /joint_states". En cuanto llegan la TF del pizarrón y `/joint_states`, se mueve a donde está de verdad.

**Desde una tablet:** misma red y `http://<ip de la laptop>:8080/?vista=nino` (abre directo en la vista niño). El SWITCH de la pantalla sirve con el dedo. Si la tablet va por ZeroTier o una red lenta, la vista niño no recibe el 3D (solo la interacción), así que pesa poco.

**En el robot real:** primero, en el robot, el driver, la cámara y `parte:=robot` (F2–F3). Luego, en la página, "Robot real" e Iniciar: arranca `real_mural.launch.py parte:=laptop ui:=false`. El 3D sigue al robot real con `/joint_states` y la TF del pizarrón.

---

## 2. Robot real (paso por paso, con tu OK en cada uno)

Como en las pruebas del 14-nov: en cada paso digo el comando, qué se mueve y qué esperar, y se corre solo cuando des el OK.

### F0. Preparar (no se mueve nada)

**En el robot:**

```bash
cd ~/INA_Strech_WS && git pull
source /opt/ros/humble/setup.bash && source ~/ament_ws/install/setup.bash
colcon build --symlink-install --packages-ignore muralistas_sim && source install/setup.bash
python3 -c "import cv2; print(cv2.__version__, hasattr(cv2.aruco, 'ArucoDetector'))"
```

- **Sin simulación:** en el robot no se compila `muralistas_sim` (necesita MuJoCo). `--packages-ignore` hace como si no existiera; `muralistas_bringup` ya no depende de él.
- **OpenCV:** la última línea debe decir 4.7 o más y `True`. Si dice `False`, la percepción no puede correr en el robot y se corre en la laptop con `parte:=laptop`; lo vemos en ese momento.
- **No hagas `source entorno.sh` en el robot:** es para la laptop. Pone `PYTHONNOUSERSITE=1`, que esconde `stretch_body` (instalado en `~/.local`), y el driver falla con `No module named 'stretch_body'`. Si pasó, `unset PYTHONNOUSERSITE` o abre otra terminal.
- **Red:** en la laptop y en el robot, el mismo `export ROS_DOMAIN_ID=<n>`. Con el driver corriendo, `ros2 topic list` en la laptop debe mostrar `/joint_states` del robot.

### F1. El pizarrón físico (no se mueve nada)

1. **Imprimir los marcadores:**

    ```bash
    ros2 run muralistas_perception generar_arucos --salida ~/arucos
    ```

    Salen 6 hojas con cuadros de 15.5 cm (`marker_size`). Imprime al 100% y mide el cuadro negro: lo que mida va en `marker_size` (los impresos el 16-nov miden 15.5 cm).
2. **Pegarlos** con su centro a 10 cm (`margin/2`) del borde de abajo o de arriba, en sentido antihorario: ID 0 abajo a la izquierda, 1 abajo al centro, 2 abajo a la derecha, 3 arriba a la derecha, 4 arriba al centro, 5 arriba a la izquierda. Los de las esquinas van también a 10 cm del borde lateral; los del centro, a la mitad del ancho (1.0475 m). Cada hoja dice dónde va.
    - **Como quedaron en el cristal del Lab 345 (16-nov):** del piso al borde de abajo del cuadro negro de los ArUco de abajo, 21.5 cm; del piso al borde de arriba del cuadro negro de los de arriba, 118 cm (centros a 29.25 y 110.25 cm). En `mural.yaml` eso es `bottom_height: 0.1925` y `height: 1.01`: el "pizarrón" del código es el rectángulo con los centros de los ArUco a 10 cm de sus bordes. Si los vuelves a pegar, recalcula: `bottom_height` = centro de abajo − 0.10; `height` = (centro de arriba − centro de abajo) + 0.20.
    - **Orientación:** pega cada hoja derecha, con la regla y el texto *debajo* del cuadro y leyéndose horizontal. El estimador usa qué esquina del marcador es cuál; un marcador girado 90° descuadra el pizarrón.
    - **Blanco alrededor:** el cuadro negro necesita blanco a su alrededor, idealmente 2.5 cm por lado. Si la superficie es oscura o de cristal (como el azul del 16-nov), pega cada marcador sobre una hoja blanca entera para no quedarte con 1 cm de borde.
    - **Cristal:** cuida que no se refleje una lámpara o ventana encima de un marcador. La cámara de profundidad casi no ve el vidrio: `check_plane` puede salir raro (no detiene nada), y el azul del fondo puede confundir la detección de la punta azul en la calibración.
3. **Zona de trabajo.** Va entre las dos filas de ArUco (centro a `work_center_z: 0.6975` m del piso, de 0.3975 a 0.9975 m) y a la derecha de la junta del cristal (`work_center_u: 1.495`: de 1.095 a 1.895 m desde el borde izquierdo, 4.75 cm después de la junta). Si cambian los ArUco o la junta, se ajustan esos dos valores en `config/mural.yaml`.
4. **Colocar el robot** paralelo al pizarrón, con la pared a su derecha, centrado a lo ancho (frente a la junta, a 1.0475 m del borde izquierdo) y con el centro de la base a 0.75 m de la pared (`scan.wall_distance` en `config/control.yaml`; si lo pones a otra distancia, cámbialo ahí). Para dibujar, la base se recorre sola hacia la zona.
    - Para acomodarlo con el control: `ros2 run joy joy_node` y `ros2 run muralistas_control teleop_base` (joystick izquierdo avanza, derecho gira; ciérralo antes de F3). No probado todavía en el robot.

### F2. Driver y cámara (no se mueve nada)

En una terminal del robot, el driver:

```bash
ros2 launch stretch_core stretch_driver.launch.py mode:=trajectory broadcast_odom_tf:=True
```

En otra terminal del robot, la cámara:

```bash
ros2 launch stretch_core d435i_high_resolution.launch.py
```

Si su versión de `stretch_core` tiene otro nombre para el launch de la cámara de la cabeza, usamos ese.

Comprobaciones:

```bash
ros2 topic hz /camera/color/image_raw
```

```bash
ros2 topic hz /camera/aligned_depth_to_color/image_raw
```

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

**Qué esperar:** las imágenes a 10–30 Hz, y `odom → base_link` con números. Ese marco es el que faltaba el 14-nov.

### F3. Percepción, planeación y control en el robot (sí se mueve)

```bash
ros2 launch muralistas_bringup real_mural.launch.py parte:=robot
```

**Qué se mueve:**
- El robot va a la pose inicial (elevador 0.6 m, brazo casi recogido, muñeca derecha).
- Baja el elevador a 0.2 m, barre la cabeza (3 poses: `(-0.67, -0.42), (-1.57, -0.58), (-2.47, -0.42)`) y regresa el brazo.
- Si ve el marcador, calibra la punta.
- La base no se mueve.

**Qué esperar:**
- En el log: "listo" (o "sin mural" si no encontró el pizarrón).
- `ros2 topic echo /perception/board --once` debe dar `markers_used: 6` (con 4 o 5 también se ubica, pero hay que ajustar `head_scan`).
- `ros2 topic echo /perception/tool_offset --once` debe dar la punta del plumón en `link_grasp_center`.

Compara la punta con la regla (punta del marcador respecto a la pinza) y escribe el valor medido en `config/control_real.yaml`, en `tool_offset`.

**Si no segmenta el plumón:** hay que ajustar `brush.hsv_low` y `brush.hsv_high` en `config/perception_real.yaml` a la luz del salón, y medir `tip_beyond_body` y `body_radius`.

### F4. Primer contacto con el pizarrón (sí se mueve, y toca)

En la laptop, con F3 corriendo en el robot:

```bash
ros2 launch muralistas_bringup real_mural.launch.py parte:=laptop interaccion:=S modo:=figuras nivel:=3
```

Elige **Línea**, fila "En medio", casilla 2.

**Qué se mueve:** base, elevador y brazo. El robot se acerca a 3 cm del pizarrón, apoya el marcador 3 mm (`press_depth: 0.003`), pinta una línea de unos 12 cm y lo levanta.

**Qué esperar:** una línea azul dentro de la casilla.
- Si el marcador no pinta, sube `press_depth` de 1 en 1 mm.
- Si empuja de más, bájalo.
- Ten a la mano el paro del robot.

### F5. Joystick en el robot (sí se mueve)

```bash
ros2 launch muralistas_bringup real_mural.launch.py parte:=laptop interaccion:=J2 modo:=libre
```

Es el mismo flujo que S4, con el Pro Controller. Prueba un trazo levantado y otro pegado. Luego deja el marcador apoyado 10 s: debe levantarse solo.

### F6. Rehabilitación en el robot (sí se mueve)

```bash
ros2 launch muralistas_bringup real_mural.launch.py parte:=laptop interaccion:=S modo:=rehabilitacion etapa:=0
```

```bash
ros2 launch muralistas_bringup real_mural.launch.py parte:=laptop interaccion:=J1 modo:=rehabilitacion asistencia:=alta
```

Es el mismo flujo que S3 y S5. El pizarrón no se borra solo: entre intentos lo borra el adulto, o se dibuja encima.

### F7. Deriva de la base y muñeca (17-nov, sí se mueve)

Al pintar en el robot real, la presión del marcador a veces hace que la base gire o patine, y la odometría de las ruedas no lo ve; también la muñeca (yaw) se desvía cuando el marcador se atora. Cambios:

- **Más lento y con rampa** (`control_real.yaml`): `max_draw_speed: 0.025` m/s y `draw_accel: 0.05` m/s², para que la base no arranque ni frene de golpe.
- **El pizarrón se recoloca antes de cada trazo:** antes de apoyar el marcador, la cabeza mira la columna de ArUco más cercana (abajo y arriba: 2 marcadores) y espera hasta 3 s una corrección calculada solo con lo visto en los últimos 2 s y con 2 ArUco o más (`board_refresh*` en `control.yaml`; `board.fresh_*` en `perception.yaml`). La corrección es en el piso (x, y, giro) sobre la ubicación completa del arranque. Si la base patinó en un trazo, el siguiente empieza bien. No corrige a mitad del trazo.
- **Si el brazo tapa un ArUco:** cuando el trazo empieza junto a los marcadores de la columna más cercana (por ejemplo, la casilla de abajo a la izquierda, junto al ArUco 1), la pinza los tapa y solo se veía uno (en simulación salía `No vi 2 ArUco en 3 s`). Ahora se mira primero otra columna si el trazo empieza a menos de 25 cm (`occlusion_radius`), y si en 3 s no se ven 2, se prueba la siguiente (`board_refresh_columns: 2`). En el log sale `Pizarrón ubicado con la columna u=2.00 (antes: u=1.05)`. Probado con el sol en esa casilla: 9 de 9 trazos ubicados.
- **Muñeca:** cada trazo manda la muñeca a 0 (`hold_wrist`); antes de apoyar, si se desvió más de `wrist_tolerance` (1.7°) se endereza, y al terminar de pintar se avisa en el log si se desvió.

**Cambios del 17-nov en la tarde** (en la prueba el brazo a veces aplastaba el marcador contra la pared y otras apenas tocaba):
- **La corrección ya no toca la profundidad:** solo mueve el pizarrón a lo largo de la pared (`board.fresh_mode: along_wall`). La profundidad y el giro se quedan los del barrido del arranque, que se congela en cuanto se vieron los 6 ArUco (`board.lock_full`). Con una sola columna el giro salía mal: 1° de error son ~1 cm de profundidad a 50 cm. Una corrección de más de 8 cm o 4° se descarta (en la prueba salió una de 236 mm), y los cuadros con la cámara en movimiento no se usan.
- **Calibración de la punta:** la percepción descarta las de dispersión mayor a 5 mm (`brush.max_spread`). En la prueba un arranque dio 30 mm de dispersión y la punta quedó 3 cm corrida respecto a la del siguiente. La última calibración buena se guarda en el robot (`datos/punta_calibrada.yaml`) y se usa si la del arranque se descarta. **Si mueves el marcador en la pinza, borra ese archivo.**
- **Arranque:** los movimientos de arranque se hacen a ≤0.10 m/s. El driver rechazaba bajar el elevador 0.4 m en 2 s (`Joint traj not valid ... 0.15 vel`), y por eso no bajaba en el barrido.
- **Registro:** `punta_*.csv` trae ahora `w` (distancia de la punta al pizarrón según el control; negativa = dentro), el estado del control, el brazo (`brazo_m`, `esfuerzo_brazo`), `esfuerzo_elevador` y la muñeca (yaw, pitch). Con eso se ve si aplasta, si no llega, o si la muñeca se desvía.
- **Pendiente (siguiente prueba en el robot):** encontrar la pared tocándola, con el esfuerzo del brazo. Primero hay que confirmar que `/joint_states` trae `effort` para el brazo: `ros2 topic echo /joint_states --once`.

**En simulación (primero):**

```bash
ros2 launch muralistas_bringup sim_mural.launch.py interaccion:=S modo:=figuras nivel:=3
```

Elige una línea. **Qué esperar:** antes de apoyar, la cabeza gira hacia la columna de ArUco más cercana (estado "ubicar", ~1–2 s) y luego pinta. En el log no debe salir `No vi 2 ArUco en 3 s`. Como en la simulación la base no patina, no debe salir `Pizarrón corregido ...` con más de 5 mm. `ros2 topic echo /perception/board --once` muestra `fresh_markers: 2` (o más) y `correction_mm` cerca de 0.

**En el robot** (después de `git pull` y compilar con `--packages-ignore muralistas_sim`; cambió `Board.msg`, así que se recompila todo): F3 y luego F6. **Qué esperar:** lo mismo que en la simulación. Cuando la base patine, en el log sale `Pizarrón corregido con 2 ArUco recientes: N mm, ±X° de deriva` y el siguiente trazo cae en su lugar. Si sale `No vi 2 ArUco en 3 s`, revisa en `/perception/debug_image` (comprimida) qué ve la cabeza: el pan/tilt que intentó sale en el mismo mensaje. Si la muñeca se atora, sale `La muñeca se desvió al pintar ...` con los grados.

---

## 3. Si el pizarrón cambia de tamaño

El pizarrón de pruebas es el cristal del Lab 345: **2.095 × 1.01 m** entre ArUco (de 15.5 cm), con el borde a 0.1925 m, y así viene configurado. Para otro tamaño casi todo se ajusta solo: la percepción, la simulación, el planeador, las pantallas, el control y **el barrido de la cabeza** salen de `config/mural.yaml`. Los ArUco del centro se recolocan solos a la mitad del ancho, y la simulación centra el pizarrón y lo pone a `bottom_height`.

### Lo que hay que cambiar

En `config/mural.yaml`:

```yaml
      width: 2.095          # ancho (m)
      height: 1.01          # alto (m)
      bottom_height: 0.1925 # altura del borde de abajo sobre el piso (m), medida en el salón
```

Y en `config/control.yaml`, solo si el robot no queda a 0.75 m de la pared:

```yaml
    scan:
      wall_distance: 0.75   # del centro de la base a la pared (m)
```

Después: `source entorno.sh && mbuild && source entorno.sh` y S1 (o F3 en el robot). En el log salen las poses calculadas (`Barrido de cabeza (pan, tilt): ...`) y debe salir `Mural ubicado (6 de 6 marcadores)`.

### Lo que no cambia solo (y por qué)

- **La zona de trabajo se queda en 80 × 60 cm**, con su centro donde digan `work_center_z` (altura sobre el piso) y `work_center_u` (−1 = centrada a lo ancho; en el cristal va a la derecha de la junta). No crece con el pizarrón porque depende del niño y del robot:
    - el elevador lleva la punta de ~0.12 a ~1.20 m del piso, así que la zona termina en 1.05 m para dejar margen;
    - horizontalmente la mueve la base, y entre más se mueve, más deriva acumula la odometría hasta volver a ver un ArUco;
    - la cuadrícula del barrido (4 × 3) da casillas de 20 cm; más columnas alargan el barrido del switch.
- **Para una zona más grande** (por ejemplo 1.20 × 0.60 m), cambia `work_width`/`work_height`. Para mantener casillas cuadradas, ajusta también `cols`/`rows` (casilla = ancho / columnas; 1.20 m con 6 columnas da 20 cm). `template_size` es el lado de las plantillas de rehabilitación.
- **Si el pizarrón está muy alto** (borde de abajo arriba de ~0.45 m), la zona ya no cabe a su altura: se recorta sola para no pisar el margen de los marcadores y queda más arriba de lo planeado. El robot no alcanza a pintar arriba de ~1.20 m.
- **Tamaño de los marcadores:** con 2.1–2.4 m de ancho, las esquinas quedan a ~1.2–1.35 m de la cámara y a 52–56° de lado, por eso son de ~15 cm (`marker_size` es lo que mida el cuadro negro impreso). Para un pizarrón chico (1.5 m o menos) bastan 10 cm: `marker_size: 0.10` y `margin: 0.14` (el margen es el marcador más 2.5 cm de blanco de cada lado).

### Cómo se calcula el barrido

`muralistas_common/head_scan.py` calcula, para cada ArUco, a dónde tiene que mirar la cabeza: el robot está centrado a `wall_distance` de la pared y la cámara está a 1.30 m del piso. La cámara va girada: ve ±21° a los lados y ±34° arriba y abajo. Luego junta los marcadores en el menor número de poses que los dejen a 8° o más del borde de la imagen (`scan.margin_deg`), contando lo que mide cada marcador.

| Pizarrón | Poses (pan, tilt) |
|---|---|
| 2.095 × 1.01, borde a 0.1925 m, marcadores de 15.5 cm (cristal Lab 345) | (−0.67, −0.42), (−1.57, −0.58), (−2.47, −0.42) |
| 2.095 × 1.18, borde a 0.20 m, marcadores de 15.5 cm | (−0.67, −0.35), (−1.57, −0.93), (−1.57, −0.03), (−2.47, −0.35) |
| 2.40 × 1.18, borde a 0.20 m | (−0.60, −0.32), (−1.57, −0.93), (−1.57, −0.03), (−2.54, −0.32) |
| 2.00 × 1.50, borde a 0.10 m | 6 poses: izquierda, centro y derecha, cada una abajo y arriba |
| 1.50 × 1.00, borde a 0.225 m, marcadores de 10 cm | (−0.83, −0.46), (−1.57, −0.55), (−2.31, −0.46) |

Para poner las poses a mano: `head_scan_auto: false` y la lista en `head_scan`.

**Por qué el brazo baja durante el barrido:** el ArUco de abajo al centro queda en la misma línea que el brazo. Con el elevador a la altura de trabajo, el pincel lo tapa desde cualquier ángulo de la cabeza. Con el elevador a 0.2 m y el brazo recogido (`scan_pose: [0.2, 0.0]`), el brazo queda debajo de la línea de vista.

---

## 4. Lo que no está hecho o no está probado

- **J3 continuo** (opcional en la planeación): mantener el switch para pintar mientras el joystick dibuja varios trazos de una vez. **No está implementado**; J3 funciona igual que J2.
- **Borrar en J1 en modo libre** (quieto en el inicio del fantasma) choca con dibujar una figura cerrada. Para cerrar una figura en J1, hay que parar a 2 cm o más del inicio.
- **Altura del pizarrón:** el primer pizarrón real empezaba a 0.925 m del piso, y el robot solo alcanza con la punta hasta ~1.19 m (elevador a 1.08 m + 0.115 m de la pinza): no cabía la zona de trabajo. Se cambió al cristal del Lab 345, que empieza desde el piso; con los ArUco como quedaron pegados, la zona va de 0.3975 a 0.9975 m (dentro del alcance). Regla: el borde de abajo del pizarrón tiene que estar a 0.45 m o menos.
- **El pizarrón de 240 × 118 pasó S1 en simulación** (6 de 6). Falta repetir S1 con las medidas del cristal (3 poses de barrido, zona a la derecha de la junta), S2–S5 con la zona nueva y todo en el robot.
- **Los umbrales de la calibración, la asistencia y las estrellas** son propuestas de la planeación: falta validarlos con terapeutas.
- **Métricas (corregido el 21-nov):** la suavidad ahora es por movimiento, la cobertura tiene la tolerancia escalada y el teclado queda marcado (ver "Qué mide cada métrica" en el README). Los intentos anteriores se recalculan con `ros2 run muralistas_hri recalcular_intentos`.
- **La precisión del robot no se mide todavía.** El error y la cobertura son del trazo del niño (el cursor) contra la plantilla, al confirmar y antes de que el robot pinte. Falta medir lo que pintó el robot: la punta registrada en `punta_*.csv` contra el trazo pedido, y la tinta real con la cámara.

## 5. Siguientes pasos

1. **S1 con las medidas del cristal:** que el barrido de 3 poses vea los 6 ArUco. Luego repetir S2 y S3 con la zona nueva y las métricas de precisión (las del README son del papel de 3 m).
2. **Robot real, F0 a F6.** Ahí se miden los valores que faltan:
    - `tool_offset` del plumón;
    - `press_depth`;
    - el HSV del azul con la luz del salón;
    - la altura del pizarrón (`bottom_height`) y la distancia del robot a la pared (`scan.wall_distance`).
3. ~~Commit de las medidas del cristal~~: ya están en `main` (`faa310f`, `dbef6cc`, `8c6be4b`).
4. **Pendientes de la planeación** que no puedo decidir yo:
    - terapeuta que valide umbrales y duración;
    - nivel MACS de cada niño;
    - modelo de joystick y switch de la cajita;
    - comité de ética, consentimiento y asentimiento;
    - gamificación final.
5. **Mejoras:**
    - J3 continuo;
    - sonidos y colección de figuras para la gamificación;
    - medir la tinta real con la cámara (segmentar el azul);
    - la cajita física.
6. **Ordenar el entorno de Python:** que el `.venv` traiga una SciPy compatible con NumPy 1.26, para quitar el aviso.

---

## 6. Comandos rápidos

Chuleta para lanzar todo. El detalle de cada paso y qué esperar está en las secciones 1 y 2.

### Laptop: preparar la terminal (siempre)

```bash
cd ~/Documents/Heal_Then_Proyectos/ICORR/INA_Strech_WS && source entorno.sh
```

Activa ROS 2, el `.venv` y lo compilado. **Solo en la laptop, nunca en el robot.**

```bash
source entorno.sh && mbuild && source entorno.sh
```

Compila después de un cambio o de un `git pull`. `mbuild` lo define `entorno.sh`: en una terminal nueva primero va el `source` (si no, sale `command not found: mbuild`), y el segundo `source` carga los paquetes recién compilados.

**`mbuild` contra `colcon build`.** colcon compila cada paquete con su herramienta: CMake y make para `muralistas_interfaces` (mensajes), `setup.py` para los de Python. `mbuild` es solo un atajo:

```bash
cd "$INA_STRECH_WS" && "$VIRTUAL_ENV/bin/python" -m colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE="$VIRTUAL_ENV/bin/python"
```

- **En la laptop** hay que usar `mbuild`. colcon corre con el Python del `.venv` (el `colcon` a secas usa el del sistema, se mezcla con numpy 2 y OpenCV 5 de `~/.local` y falla con `option --uninstall not recognized`), y CMake genera los mensajes para ese mismo Python.
- **En el robot** va `colcon build --symlink-install --packages-ignore muralistas_sim` a secas: ahí no hay `.venv`, y el Python del sistema es el que tiene `stretch_body`.
- **Con `--symlink-install`,** los `.py`, `.yaml` y los archivos de la página (`.js`, `.css`, `.html`) quedan enlazados. Al cambiarlos basta con relanzar el nodo, o recargar la página; solo hay que recompilar si agregas archivos o paquetes, o si cambias mensajes (`.msg`).

### Simulación (solo laptop)

```bash
export ROS_DOMAIN_ID=77
```

Opcional: otro dominio para que la simulación no se cruce con el robot si está prendido.

```bash
ros2 launch muralistas_bringup estacion.launch.py
```

Abre la estación en `http://localhost:8080`. En Sesión: Simulación, perfil o personalizado, e **Iniciar**. Desde ahí se maneja todo (switch = espacio, joystick = flechas).

```bash
ros2 launch muralistas_bringup sim_mural.launch.py
```

Sin estación: simulación con las pantallas de Tk, modo S y figuras. Variantes: `modo:=rehabilitacion`, `interaccion:=J2 modo:=libre`, `interaccion:=J1 modo:=rehabilitacion asistencia:=alta`, `perfil:=datos/perfil_<...>.yaml`, `viewer:=false`.

```bash
ros2 launch muralistas_bringup calibracion.launch.py user_id:=nino_01 mando:=teclado
```

Calibración C1–C7 (sin robot). Deja `datos/perfil_<usuario>_<fecha>.yaml`.

### Robot real: en el robot (cada terminal)

```bash
ssh hello-robot@10.244.202.31
```

Entrar al robot (pide la contraseña).

```bash
export ROS_DOMAIN_ID=42 && source /opt/ros/humble/setup.bash && source ~/ament_ws/install/setup.bash && source ~/INA_Strech_WS/install/setup.bash
```

Preparar la terminal del robot. **Sin `entorno.sh`**: esconde `stretch_body` y el driver falla con `No module named 'stretch_body'`.

```bash
cd ~/INA_Strech_WS && git pull && colcon build --symlink-install --packages-ignore muralistas_sim && source install/setup.bash
```

Bajar cambios y compilar en el robot (sin la simulación).

```bash
stretch_free_robot_process.py
```

Si el driver dice `Another process is already using Stretch`: libera el robot (al prender, el robot arranca solo el teleop del control).

```bash
stretch_robot_home.py
```

Homing, si el robot no está homeado (se mueve solo: deja libre el área).

**Terminal 1, el driver:**

```bash
ros2 launch stretch_core stretch_driver.launch.py mode:=trajectory broadcast_odom_tf:=True
```

Debe quedarse corriendo y decir `Changed to mode = trajectory`. No mueve nada.

**Terminal 2, la cámara de la cabeza:**

```bash
ros2 launch stretch_core d435i_high_resolution.launch.py
```

Debe decir `RealSense Node Is Up!`. Los avisos de "re-enable the stream" y "63 is invalid" son normales.

**Terminal 3, percepción, planeación y control (sí se mueve):**

```bash
ros2 launch muralistas_bringup real_mural.launch.py parte:=robot
```

Pose inicial, baja el elevador, barre la cabeza (3 poses), calibra la punta y queda en **"listo"** (`Mural ubicado (6 de 6 marcadores)`).

**Pinza** (con el driver corriendo; mejor sin el control a mitad de un movimiento):

```bash
ros2 run muralistas_control pinza 0.4
```

Abre la pinza, para meter el plumón.

```bash
ros2 run muralistas_control pinza 0.0
```

Casi cerrada.

```bash
ros2 run muralistas_control pinza -0.2
```

Aprieta el plumón. No acepta menos de -0.3. Imprime `Pinza: <antes> -> <después>` y `Listo`.

**Mover la base con el control** (para acomodar el robot; ciérralo antes de la terminal 3):

```bash
ros2 run joy joy_node
```

```bash
ros2 run muralistas_control teleop_base
```

Joystick izquierdo = avanzar, derecho = girar. Pone el driver en modo navigation y al salir lo regresa a trajectory. Sin probar en el robot.

**Comprobaciones (en el robot, no mueven nada):**

```bash
ros2 topic hz /camera/color/image_raw
```

La cámara publica (~15 Hz). **No lo corras desde la laptop:** la imagen cruda satura la red y tira el SSH.

```bash
ros2 topic echo /perception/board --once
```

`markers_used: 6`, `fresh_markers` ≥ 2 y `correction_mm` de pocos milímetros.

```bash
ros2 topic echo /joint_states --once
```

Articulaciones y su `effort` (para el contacto por esfuerzo, pendiente).

```bash
ros2 param set /control board_refresh false
```

Apaga la corrección del pizarrón antes de cada trazo, sin recompilar, si algo se ve raro.

```bash
rm ~/INA_Strech_WS/datos/punta_calibrada.yaml
```

Olvida la última punta calibrada (si moviste el plumón en la pinza).

### Robot real: en la laptop

```bash
export ROS_DOMAIN_ID=42
```

El mismo dominio que el robot (ya está en tu `~/.zshrc`).

```bash
ros2 launch muralistas_bringup estacion.launch.py
```

Estación en `http://localhost:8080`. En Sesión: **Robot real**, la interacción, e **Iniciar**. Arranca `real_mural.launch.py parte:=laptop ui:=false`, y el 3D sigue al robot real.

```bash
ros2 launch muralistas_bringup real_mural.launch.py parte:=laptop interaccion:=S modo:=figuras nivel:=3
```

Sin estación: la parte de la laptop con las pantallas de Tk. Variantes como en F4–F6 (`interaccion:=J2 modo:=libre`, `interaccion:=J1 modo:=rehabilitacion asistencia:=alta`).

```bash
ros2 run rqt_image_view rqt_image_view /camera/color/image_raw/compressed
```

Ver la cámara del robot desde la laptop, siempre la **comprimida**.

### Paro

- **El principal:** el botón del robot.
- **En la página:** PARO (o `p` / Esc) y Reanudar (`r`). En el Pro Controller: `+`.
- **Para cerrar todo:** Ctrl+C en cada terminal, o Detener en la estación.
