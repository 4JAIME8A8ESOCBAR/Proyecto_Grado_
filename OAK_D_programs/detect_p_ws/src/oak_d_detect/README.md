# oak_d_detect

Ejecuta un modelo **YOLO de postura** (`best.blob`, clases `standing` / `lying`)
**dentro de la OAK-D** (en su VPU) y publica, para cada persona detectada, la
**distancia** desde la cámara.

---

## 1. Qué hace exactamente

```
CAM_A (RGB) ──640x640 BGR──┬──> NeuralNetwork (best.blob)  ← corre EN la camara (VPU)
                           │            │
                           │            └── output0 crudo ──> decode YOLOv8 en el host (numpy)
                           │
                           └──> StereoDepth.inputAlignTo
CAM_B / CAM_C (estereo) ───────> StereoDepth ── profundidad (mm, alineada al RGB)
                                                    │
                     centro de cada caja ───────────┘  -> distancia (m)
```

* **La red se ejecuta en la cámara.** El host solo decodifica la salida y lee
  la profundidad. No hay `ultralytics`, `torch` ni frameworks en tiempo de
  ejecución.
* **La profundidad está alineada al mismo frame que ve el modelo**, así que la
  distancia se lee directamente en el centro de cada caja.

## 2. Por qué NO se usa `depthai_ros_driver_v3`

El driver instalado (`3.3.0`) **no puede cargar un `.blob` propio**:

* su único parámetro de red es `i_nn_model`, que resuelve nombres del *model
  zoo* de Luxonis (`yolov6-nano`, …) y descarga un `.superblob`; no acepta una
  ruta a un `.blob`;
* el soporte para archivos locales (`i_nn_archive`) llegó recién en la `3.4.0`;
* además, el decodificador *on-device* de DepthAI v3 exige una salida de
  `4 + nc + 1` canales (con *objectness*), y `best.blob` produce `4 + nc = 6`.
  Por eso la decodificación se hace en el host.

Como una OAK-D solo puede tener **un dueño**, este paquete abre la cámara él
mismo. **No lances el driver y este nodo a la vez.**

## 3. Requisitos

* ROS 2 **Humble** (probado) o **Jazzy** (Raspberry Pi 5 — ver §9).
* `depthai` (Python) >= 3.x → `pip install depthai`
* `numpy`, `opencv-python`
* La OAK-D conectada por **USB 3**.
* `vision_msgs` (`sudo apt install ros-<distro>-vision-msgs`).
* **No** hace falta `cv_bridge` (el paquete arma los `sensor_msgs/Image` a
  mano), lo que además evita el choque OpenCV 4 vs 5.

## 4. Compilar y ejecutar

```bash
cd ~/Documents/Proyecto_G/OAK_D_programs/detect_p_ws
colcon build --packages-select oak_d_detect
source install/setup.bash
ros2 launch oak_d_detect oak_d_detect.launch.py
```

Comprobar las salidas en otra terminal:

```bash
source ~/Documents/Proyecto_G/OAK_D_programs/detect_p_ws/install/setup.bash
ros2 topic echo /oak/nn/detections
ros2 run rqt_image_view rqt_image_view /oak/rgb/image_annotated
```

## 5. Topics publicados

| Topic | Tipo | Contenido |
|---|---|---|
| `/oak/nn/detections` | `vision_msgs/Detection2DArray` | una `Detection2D` por persona |
| `/oak/rgb/image_annotated` | `sensor_msgs/Image` (`bgr8`) | imagen 640x640 con cajas y distancia |

Para cada detección:

* `results[0].hypothesis.class_id` → `"standing"` o `"lying"`
* `results[0].hypothesis.score` → confianza
* `results[0].pose.pose.position.z` → **distancia en metros**
* `results[0].pose.pose.position.x/y` → posición lateral (aprox., pinhole)
* `bbox.center` / `bbox.size_x/size_y` → caja en píxeles del input (640x640)
* `header.frame_id` → `oak_rgb_camera_optical_frame`

## 6. Parámetros (`config/params.yaml`)

| Parámetro | Default | Qué hace |
|---|---|---|
| `model_blob` | `""` | ruta al `.blob`; vacío = `models/best.blob` |
| `class_names` | `["standing","lying"]` | nombres, en el orden de entrenamiento |
| `confidence_threshold` | `0.5` | umbral de confianza |
| `iou_threshold` | `0.45` | umbral de NMS |
| `input_size` | `640` | lado de entrada del blob |
| `input_type` | `BGR888p` | formato que ve el blob |
| `resize_mode` | `CROP` | cómo se encuadra el cuadrado 640x640: `CROP` (recorta el centro), `LETTERBOX` (barras negras), `STRETCH` (deforma) |
| `undistort` | `true` | rectifica la RGB antes de alinear la profundidad (recomendado por DepthAI; mejora la precisión de la distancia) |
| `fps` | `15.0` | ritmo de trabajo (RGB/entrada del modelo) |
| `stereo_fps` | `10.0` | fps del estéreo (profundidad). Ver nota más abajo |
| `min_distance` / `max_distance` | `0.3` / `6.0` | rango válido de distancia (m) |
| `depth_roi_radius` | `4` | ventana (px) para la mediana de profundidad |
| `publish_image` | `true` | publicar la imagen anotada |

### Sobre `stereo_fps` (por qué 10)

En una OAK-D (RVC2) la red y el estéreo comparten VPU/memoria. Medido en esta
cámara:

| fps del estéreo | fps de la red | ancho de banda de la profundidad |
|---|---|---|
| 30 | ~6.4 | ~15.4 MB/s |
| **10** | **~7.0** | **~5.1 MB/s** |
| 2 | ~7.4 | ~1.0 MB/s |

La profundidad se lee **una vez por detección** (~7 Hz), así que correrla a 30
fps solo desperdicia USB y VPU. Con `stereo_fps: 10` se gana algo de ritmo de
red, se libera ~2/3 del ancho de banda de la profundidad y se calienta menos la
cámara. **No bajes a 5**: la profundidad iría por debajo del ritmo de detección
y algunas detecciones reusarían un frame de hasta 200 ms.

## 7. Cambiar de modelo

Reemplaza `models/best.blob` por tu nuevo blob (mismo formato de export de
Ultralytics, entrada 640x640) y reconstruye. Si cambian las clases, edita
`class_names` en `config/params.yaml`.

## 8. Solución de problemas

* **`No se pudo iniciar la OAK-D: No available devices`** → cámara
  desconectada o la está usando otro proceso (`depthai_ros_driver_v3`).
* **No detecta nada / cajas sin sentido** → el `input_type` no coincide con
  cómo se compiló el blob. Prueba `RGB888p` en `params.yaml`.
* **Detecta pero sin distancia** → sube `max_distance` o baja
  `confidence_threshold`; también revisa que la escena tenga textura para el
  estéreo.
* **`colcon build` falla con `canonicalize_version() got an unexpected keyword
  argument 'strip_trailing_zero'`** → tu `setuptools` (84.x, en `~/.local`) es
  demasiado nuevo para el `packaging` del sistema (21.3). Se arregla con:
  `python3 -m pip install --user -U "packaging>=24"` y volver a compilar.
* **`colcon` avisa `setuptools<80 ... but you have setuptools 84`** → es solo
  un aviso del resolutor; la compilación funciona igual.
* **Aviso `The input connected to inputAlignTo is distorted`** → la profundidad
  no quedaría perfectamente alineada con la RGB. Se corrige con
  `undistort: true` (ya viene activado por defecto).
* **`KeyError: 16` en `cv_bridge` o `_ARRAY_API not found`** → choque entre tu
  OpenCV 5 (`~/.local`) y un `cv_bridge` compilado para OpenCV 4. Este paquete
  **ya no usa `cv_bridge`** (arma los `sensor_msgs/Image` a mano), así que no le
  afecta; pero otros paquetes tuyos que sí lo usen seguirán viéndolo.

## 9. Raspberry Pi 5 + ROS 2 Jazzy

El paquete corre en Jazzy **sin cambios de código**: la versión de
`vision_msgs` en Jazzy (4.2.0) tiene exactamente los mismos campos que usa el
nodo (`Detection2D`, `ObjectHypothesisWithPose`, `ObjectHypothesis`,
`BoundingBox2D`, `Pose2D`).

Instalación:

```bash
sudo apt install ros-jazzy-vision-msgs python3-opencv libusb-1.0-0
pip install depthai        # trae wheel cp312/aarch64: NO compila nada
# reglas udev (usar la OAK-D sin sudo), incluidas en depthai-python:
#   bash install_udev_rules.sh   (o el script del repo)
```

Notas para la Pi 5:

* **Usa el `python3-opencv` del sistema (apt)**, no `pip install opencv-python`
  encima; así evitas el choque OpenCV 4 vs 5 descrito en §8.
* **Conecta la OAK-D a un puerto USB 3** (los azules). En USB 2 el enlace se
  estrangula (con estéreo grande la profundidad cae a ~15 fps).
* **El modelo corre en la OAK-D, no en la Pi.** La Pi 5 solo decodifica la
  salida (~1 ms/frame), así que va sobradísima; el techo de ~7 fps lo pone la
  cámara, no el host.
* `stereo_fps: 10` (por defecto) es la configuración recomendada en la Pi 5.

## 10. Integracion con RViz2 (figura de la persona detectada)

Mientras el robot mapea (SLAM_toolbox, frame `/map` / `base_link`), el nodo
`oak_d_detect` detecta a la persona y **publica una figura en RViz2** para que el
robot "vea" donde esta ella.

* **Topico nuevo:** `/oak/person_marker` (`visualization_msgs/MarkerArray`).
* **Frame del marker:** `base_link` (configurable con `marker_frame`).
* **Figura:** esfera (`Marker.SPHERE`) de radio `marker_radius` (0.1 m); verde =
  `standing`, azul = `lying`.
* **Criterio de confirmacion (importante):** 4 detecciones consecutivas con la
  misma distancia, dentro de `[-person_dist_tol, +person_dist_tol]` (default
  ±0.05 m). **Hasta cumplirse, no se publica la figura.**

Flujo:

1. El robot mapea (SLAM_toolbox en `/map`).
2. El nodo detecta -> publica `/oak/nn/detections` (con `position.z` = distancia).
3. El nodo aplica el criterio y, si se confirma, publica la figura en
   `/oak/person_marker`.
4. RViz2 muestra la figura en el mapa / escena usando el frame `base_link`.

Para verla, abrir el RViz con el config que ya trae el display `Person`:

```bash
ros2 run rviz2 rviz2 -d /home/andres/Documents/Proyecto_G/robot_ws/src/scanbot_description/rviz/scanbot_person.rviz
```

o agregar manualmente en RViz2: add Display → Type `rviz_default_plugins/Marker`,
Topic `/oak/person_marker`, Frame `base_link`.

Nuevos parametros (ver §6):

* `person_confirm_frames: 4`  → cuantas detecciones consecutivas se exigen
* `person_dist_tol: 0.05`      → tolerancia (m) de estabilidad
* `marker_frame: base_link`   → frame de la figura en RViz
* `marker_radius: 0.1`         → radio de la figura (m)
