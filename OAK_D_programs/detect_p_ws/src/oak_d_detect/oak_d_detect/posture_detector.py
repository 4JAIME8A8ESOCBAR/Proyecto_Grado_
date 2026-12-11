#!/usr/bin/env python3
# =============================================================================
# oak_d_detect  ->  posture_detector.py
# -----------------------------------------------------------------------------
# Nodo ROS 2 que hace TODO el trabajo de vision:
#
#   1) Abre la OAK-D por su cuenta con un pipeline de DepthAI v3
#      (NO usa depthai_ros_driver_v3, porque ese driver no puede cargar
#       un .blob propio; ver README.md).
#   2) Carga best.blob y lo ejecuta DENTRO de la camara (VPU / Myriad X).
#      El "forward" de la red corre en el hardware de la OAK-D.
#   3) Recibe la salida cruda "output0" ([1, 4+nc, 8400]) y la decodifica
#      en el host con numpy (sin ultralytics, sin torch, sin frameworks).
#   4) Calcula la distancia camara->persona muestreando el mapa de
#      profundidad estereo en el centro de cada caja.
#   5) Publica vision_msgs/Detection2DArray con la clase (standing/lying)
#      y la distancia (en results[].pose.pose.position).
# =============================================================================

import json
import os
import array
import csv
import tarfile
import tempfile
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Vector3
from std_msgs.msg import ColorRGBA

import depthai as dai
from tf2_ros import Buffer, TransformListener
from rclpy.duration import Duration


DEFAULT_BLOB_NAME = 'best.blob'

# Frame optico de la camara RGB de la OAK-D (mismo nombre que usa
# mi_robot_rescate, para que puedas reutilizar ese ecosistema).
OPTICAL_FRAME = 'oak_rgb_camera_optical_frame'


class PostureDetector(Node):
    """Ejecuta el YOLO de postura en la OAK-D y publica detecciones + distancia."""

    # ------------------------------------------------------------------ setup
    def __init__(self):
        super().__init__('oak_d_detect')

        # ------------------------- parametros (ver config/params.yaml) -----
        self.declare_parameter('model_blob', '')          # ruta al .blob ('' = models/best.blob)
        self.declare_parameter('class_names', ['standing', 'lying'])
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('iou_threshold', 0.45)
        self.declare_parameter('input_size', 640)          # lado de entrada del blob
        self.declare_parameter('input_type', 'BGR888p')    # tipo que espera el blob
        self.declare_parameter('resize_mode', 'CROP')      # CROP | LETTERBOX | STRETCH
        self.declare_parameter('undistort', True)          # rectificar la RGB (mejor alineacion)
        self.declare_parameter('stereo_fps', 10.0)         # fps del estereo (profundidad)
        self.declare_parameter('fps', 15.0)
        self.declare_parameter('min_distance', 0.3)        # m (descarta ruido de cerca)
        self.declare_parameter('max_distance', 6.0)        # m (descarta ruido de lejos)
        self.declare_parameter('depth_roi_radius', 4)      # px de ventana para la mediana
        self.declare_parameter('horizontal_fov_deg', 69.0) # FOV aprox. de la RGB
        self.declare_parameter('vertical_fov_deg', 54.0)
        self.declare_parameter('publish_image', True)      # publicar imagen con cajas
        # --- integracion con RViz2: figura de la persona detectada ---
        self.declare_parameter('person_confirm_frames', 4)   # detecciones consecutivas para confirmar
        self.declare_parameter('person_dist_tol', 0.05)     # tolerancia (m) de estabilidad
        self.declare_parameter('marker_frame', 'base_link') # frame de RViz2 para la figura (live)
        self.declare_parameter('marker_radius', 0.1)        # radio de la figura (m)
        self.declare_parameter('marker_persistent', True)    # mantener detecciones en el mapa
        self.declare_parameter('marker_map_frame', 'map')    # frame fijo para marcadores persistentes
        # --- Guardado CSV (se reinicia/limpia en cada ejecucion) ---
        self.declare_parameter('save_csv', True)
        self.declare_parameter('csv_path', '/tmp/oak_person_detections.csv')
        self.person_confirm_frames = int(self.get_parameter('person_confirm_frames').value)
        self.person_dist_tol = float(self.get_parameter('person_dist_tol').value)
        self.marker_frame = str(self.get_parameter('marker_frame').value)
        self.marker_radius = float(self.get_parameter('marker_radius').value)
        self.marker_persistent = bool(self.get_parameter('marker_persistent').value)
        self.marker_map_frame = str(self.get_parameter('marker_map_frame').value)
        self.save_csv = bool(self.get_parameter('save_csv').value)
        self.csv_path = str(self.get_parameter('csv_path').value)
        self._csv_file = None
        self._csv_writer = None
        if self.save_csv:
            self._init_csv()

        self.class_names = list(self.get_parameter('class_names').value)
        self.conf_thr = float(self.get_parameter('confidence_threshold').value)
        self.iou_thr = float(self.get_parameter('iou_threshold').value)
        self.input_size = int(self.get_parameter('input_size').value)
        self.input_type_name = str(self.get_parameter('input_type').value)
        self.resize_mode_name = str(self.get_parameter('resize_mode').value).upper()
        self.undistort = bool(self.get_parameter('undistort').value)
        self.stereo_fps = float(self.get_parameter('stereo_fps').value)
        self.fps = float(self.get_parameter('fps').value)
        self.min_dist = float(self.get_parameter('min_distance').value)
        self.max_dist = float(self.get_parameter('max_distance').value)
        self.roi = int(self.get_parameter('depth_roi_radius').value)
        self.hfov = float(self.get_parameter('horizontal_fov_deg').value)
        self.vfov = float(self.get_parameter('vertical_fov_deg').value)
        self.publish_image = bool(self.get_parameter('publish_image').value)

        # ------------------------- estado interno --------------------------
        self.depth = None          # ultimo mapa de profundidad (uint16, mm)
        self.depth_w = 0
        self.depth_h = 0

        # ------------------------- publicadores ----------------------------
        # Mismo topico que usa el driver de Luxonis, para que tu
        # mi_robot_rescate / rviz puedan leerlo igual.
        self.pub_det = self.create_publisher(Detection2DArray, '/oak/nn/detections', 10)
        self.pub_img = None
        if self.publish_image:
            self.pub_img = self.create_publisher(Image, '/oak/rgb/image_annotated', 10)
        # Visualizacion en RViz2: figura de la persona detectada.
        self.pub_marker = self.create_publisher(MarkerArray, '/oak/person_marker', 10)
        # TF para colocar detecciones persistentes en el mapa
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._persistent_id = 1000
        # Estado de estabilidad de la deteccion personal (criterio Rviz2).
        self.stable_dist = None   # distancia actual confirmada (m)
        self.stable_n = 0         # cuantas detecciones consecutivas estan estables
        self.stable_det = None   # deteccion (dict) de la persona actual

        # ------------------------- modelo + pipeline -----------------------
        self.blob_path = self._resolve_blob()
        self.get_logger().info(f'Blob del modelo: {self.blob_path}')
        self.pipeline, self.q_nn, self.q_depth, self.q_rgb = self._create_pipeline()
        self.pipeline.start()

        # Sondeo no bloqueante: ROS hace el "spin" y este timer vacia las
        # colas de la OAK-D. Asi no hace falta un hilo extra.
        self.timer = self.create_timer(1.0 / max(self.fps, 1.0), self._tick)
        self.get_logger().info('=== oak_d_detect listo (modelo ejecutandose en la camara) ===')

    # ------------------------------------------------------------- modelo
    def _resolve_blob(self):
        """Devuelve la ruta del .blob (parametro o models/best.blob del paquete)."""
        p = str(self.get_parameter('model_blob').value)
        if p:
            return os.path.abspath(os.path.expanduser(p))
        return os.path.join(get_package_share_directory('oak_d_detect'), 'models', DEFAULT_BLOB_NAME)

    def _build_nnarchive(self, blob_path):
        """Empaqueta best.blob + config.json en un .tar que DepthAI v3 si entiende.

        DepthAI v3 no acepta un .blob "suelto": necesita un NNArchive
        (config.json + blob). Lo generamos aqui, una sola vez, para que tu
        sigas gestionando unicamente best.blob.
        """
        name = os.path.splitext(os.path.basename(blob_path))[0]
        tmp = os.path.join(tempfile.gettempdir(), 'oak_d_detect')
        os.makedirs(tmp, exist_ok=True)
        cfg_path = os.path.join(tmp, f'{name}_{self.input_size}_config.json')
        tar_path = os.path.join(tmp, f'{name}_{self.input_size}.tar')

        config = {
            'config_version': '1.0',
            'model': {
                'metadata': {
                    'name': name,
                    'path': os.path.basename(blob_path),
                    'precision': 'float16',
                },
                'inputs': [{
                    'name': 'images',
                    'dtype': 'uint8',
                    'input_type': 'image',
                    'shape': [1, 3, self.input_size, self.input_size],
                    'layout': 'NCHW',
                    'preprocessing': {
                        # En RVC2 el propio blob ya trae su normalizacion;
                        # aqui solo importa 'dai_type' (el formato que ve el blob).
                        'mean': [0.0, 0.0, 0.0],
                        'scale': [1.0, 1.0, 1.0],
                        'reverse_channels': False,
                        'interleaved_to_planar': False,
                        'dai_type': self.input_type_name,
                    },
                }],
                'outputs': [{
                    'name': 'output0',
                    'dtype': 'float16',
                    'shape': [1, 4 + len(self.class_names), 8400],
                    'layout': 'NCD',
                }],
            },
        }

        with open(cfg_path, 'w') as f:
            json.dump(config, f, indent=2)

        need = (not os.path.exists(tar_path)) or \
            (os.path.getmtime(tar_path) < os.path.getmtime(blob_path)) or \
            (os.path.getmtime(tar_path) < os.path.getmtime(cfg_path))
        if need:
            with tarfile.open(tar_path, 'w') as tar:
                tar.add(cfg_path, arcname='config.json')
                tar.add(blob_path, arcname=os.path.basename(blob_path))
            self.get_logger().info(f'NNArchive generado: {tar_path}')
        return tar_path

    # ----------------------------------------------------------- pipeline
    def _create_pipeline(self):
        """Construye el grafo DepthAI v3: RGB -> NN(on-device) + estereo."""
        archive = dai.NNArchive(self._build_nnarchive(self.blob_path))

        img_type = getattr(dai.ImgFrame.Type, self.input_type_name)
        resize_mode = getattr(dai.ImgResizeMode, self.resize_mode_name, dai.ImgResizeMode.CROP)
        size = self.input_size

        pipeline = dai.Pipeline()

        # ---- camara RGB (CAM_A): salida cuadrada para el modelo -----------
        # enableUndistortion: rectifica la imagen. Es lo que recomienda el
        # propio DepthAI para que la profundidad quede PERFECTAMENTE alineada
        # con la RGB (mismo patron que usa depthai_ros_driver_v3).
        cam_a = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        rgb_out = cam_a.requestOutput(
            (size, size), type=img_type, resizeMode=resize_mode, fps=self.fps,
            enableUndistortion=self.undistort)

        # ---- red neuronal: corre EN LA CAMARA -----------------------------
        nn = pipeline.create(dai.node.NeuralNetwork)
        nn.build(rgb_out, archive)

        # ---- estereo (CAM_B / CAM_C) para la distancia --------------------
        # stereo_fps: la profundidad NO necesita ir al maximo. Medido en esta
        # OAK-D (RVC2): a 30 fps la red da ~6.4 fps; a 10 fps da ~7.0 fps y
        # usa ~1/3 del ancho de banda USB. La profundidad solo se lee una vez
        # por deteccion (~7 Hz), asi que 10 Hz sobra y ahorra USB/VPU/calor.
        cam_b = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        cam_c = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        stereo = pipeline.create(dai.node.StereoDepth)
        stereo.build(cam_b.requestOutput((640, 400), fps=self.stereo_fps),
                     cam_c.requestOutput((640, 400), fps=self.stereo_fps))
        stereo.setLeftRightCheck(True)
        stereo.setSubpixel(True)

        # Alinear la profundidad AL MISMO frame que ve el modelo, para poder
        # leer la distancia en el centro de cada caja sin calculos extra.
        # (mismo patron que usa depthai_ros_driver_v3 internamente).
        rgb_out.link(stereo.inputAlignTo)
        stereo.inputAlignTo.setBlocking(False)

        # ---- colas hacia el host -----------  -------------------------------
        q_nn = nn.out.createOutputQueue()
        q_depth = stereo.depth.createOutputQueue()
        q_rgb = rgb_out.createOutputQueue() if self.publish_image else None
        return pipeline, q_nn, q_depth, q_rgb

    # --------------------------------------------------------------- loop
    def _latest(self, queue):
        """Devuelve el mensaje mas reciente de la cola (sin bloquear)."""
        if queue is None:
            return None
        msg = None
        while True:
            m = queue.tryGet()
            if m is None:
                break
            msg = m
        return msg

    def _tick(self):
        # 1) profundidad (nos quedamos con la ultima disponible)
        frame = self._latest(self.q_depth)
        if frame is not None:
            arr = frame.getFrame()
            if arr is not None:
                arr = np.asarray(arr)
                if arr.ndim == 3:
                    arr = arr[:, :, 0]
                self.depth = arr
                self.depth_h, self.depth_w = arr.shape[:2]

        # 2) imagen RGB (para visualizar)
        rgb_frame = self._latest(self.q_rgb)

        # 3) salida de la red
        nn_data = self._latest(self.q_nn)
        if nn_data is None:
            return

        detections = self._decode(nn_data)
        self._publish(detections, rgb_frame)

    # -------------------------------------------------------------- decode
    def _decode(self, nn_data):
        """Decodifica la salida cruda YOLOv8 -> lista de cajas en px (640x640)."""
        tensor = nn_data.getFirstTensor()
        arr = np.asarray(tensor, dtype=np.float32).reshape(-1)

        nc = len(self.class_names)
        channels = 4 + nc                      # 4 caja + nc clases (YOLOv8: sin objectness)
        if channels <= 0 or arr.size % channels != 0:
            self.get_logger().warn(f'Salida inesperada del modelo: {arr.size} valores')
            return []
        anchors = arr.size // channels

        # El blob puede reportar la salida como (anchors, channels) o
        # (channels, anchors). Elegimos la orientacion en la que las clases
        # quedan en [0, 1] (son probabilidades ya pasadas por sigmoide).
        cand = arr.reshape(anchors, channels)
        alt = arr.reshape(channels, anchors).T

        def unit_fraction(m):
            s = m[:, 4:]
            return float(np.mean((s >= 0.0) & (s <= 1.0)))

        if unit_fraction(alt) > unit_fraction(cand) + 0.05:
            cand = alt

        boxes_xywh = cand[:, :4]
        scores = cand[:, 4:4 + nc]

        class_ids = np.argmax(scores, axis=1)
        confs = scores[np.arange(scores.shape[0]), class_ids]

        keep = confs >= self.conf_thr
        if not np.any(keep):
            return []
        boxes_xywh = boxes_xywh[keep]
        class_ids = class_ids[keep]
        confs = confs[keep]

        # xywh (centro, en px del input) -> xyxy
        cx, cy, w, h = boxes_xywh.T
        boxes = np.stack([cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0], axis=1)

        idx = self._nms(boxes, confs, class_ids)

        out = []
        for i in idx:
            x1, y1, x2, y2 = boxes[i]
            out.append({
                'class_id': int(class_ids[i]),
                'score': float(confs[i]),
                'bbox': (float(x1), float(y1), float(x2), float(y2)),
            })
        return out

    def _nms(self, boxes, scores, classes):
        """Non-Maximum Suppression por clase, en numpy puro."""
        order = scores.argsort()[::-1]
        keep = []
        while order.size > 0:
            i = order[0]
            keep.append(int(i))
            if order.size == 1:
                break
            rest = order[1:]
            xx1 = np.maximum(boxes[i, 0], boxes[rest, 0])
            yy1 = np.maximum(boxes[i, 1], boxes[rest, 1])
            xx2 = np.minimum(boxes[i, 2], boxes[rest, 2])
            yy2 = np.minimum(boxes[i, 3], boxes[rest, 3])
            inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
            area_i = (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1])
            area_r = (boxes[rest, 2] - boxes[rest, 0]) * (boxes[rest, 3] - boxes[rest, 1])
            union = area_i + area_r - inter + 1e-6
            iou = inter / union
            # solo suprime cajas de la MISMA clase
            same = classes[rest] == classes[i]
            order = rest[(iou <= self.iou_thr) | (~same)]
        return keep

    # ------------------------------------------------------------ distancia
    def _distance_at(self, u, v):
        """Mediana de la profundidad (m) en una ventana alrededor de (u, v) px.

        u, v estan en pixeles del frame de entrada del modelo (640x640).
        El mapa de profundidad esta alineado a ese mismo frame.
        """
        if self.depth is None or self.depth_w == 0 or self.depth_h == 0:
            return None
        px = int(np.clip(round(u / self.input_size * self.depth_w), 0, self.depth_w - 1))
        py = int(np.clip(round(v / self.input_size * self.depth_h), 0, self.depth_h - 1))
        r = self.roi
        window = self.depth[max(0, py - r):min(self.depth_h, py + r + 1),
                            max(0, px - r):min(self.depth_w, px + r + 1)]
        valid = window[window > 0]
        if valid.size == 0:
            return None
        return float(np.median(valid)) / 1000.0   # mm -> m

    # ------------------------------------------------------------ CSV logging
    def _init_csv(self):
        """Crea (o resetea) el CSV en cada ejecucion del nodo."""
        try:
            csv_dir = os.path.dirname(self.csv_path)
            if csv_dir:
                os.makedirs(csv_dir, exist_ok=True)
            # modo 'w' => se reinicia/limpia al ejecutar el codigo
            self._csv_file = open(self.csv_path, 'w', newline='')
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow([
                'timestamp_iso', 'unix_time', 'label', 'score', 'distance_m',
                'x_m', 'y_m', 'z_m', 'frame_id'
            ])
            self._csv_file.flush()
            self.get_logger().info(f'CSV de detecciones reiniciado: {self.csv_path}')
        except Exception as e:
            self.get_logger().error(f'No se pudo crear CSV ({self.csv_path}): {e}')
            self._csv_file = None
            self._csv_writer = None

    def _log_detection_csv(self, label, score, dist, x, y, z, frame_id):
        if not self._csv_writer:
            return
        try:
            now = time.time()
            iso = time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(now)) + f'.{int((now % 1)*1000):03d}'
            self._csv_writer.writerow([
                iso, f'{now:.3f}', label, f'{float(score):.4f}', f'{float(dist):.3f}',
                f'{float(x):.3f}', f'{float(y):.3f}', f'{float(z):.3f}', frame_id
            ])
            self._csv_file.flush()
        except Exception as e:
            self.get_logger().error(f'Error escribiendo CSV: {e}')

    # ------------------------------------------------------------ visualization
    def _publish_persistent_marker(self, label, dist):
        """Publica un marcador persistente en el frame del mapa (no se borra)."""
        if not self.marker_persistent:
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                self.marker_map_frame, self.marker_frame, rclpy.time.Time(),
                timeout=Duration(seconds=0.2))
        except Exception as e:
            self.get_logger().warn(f'No se pudo transformar a {self.marker_map_frame} para marcador persistente: {e}',
                                   throttle_duration_sec=5.0)
            return

        # Punto en marker_frame (adelante del robot)
        px, py, pz = float(dist), 0.0, 0.0
        t = tf.transform.translation
        q = tf.transform.rotation
        # rotar punto por quaternion q
        qx, qy, qz, qw = q.x, q.y, q.z, q.w
        # quaternion rotation: v' = q * v * q^-1
        vx, vy, vz = px, py, pz
        tx = 2.0 * (qy * vz - qz * vy)
        ty = 2.0 * (qz * vx - qx * vz)
        tz = 2.0 * (qx * vy - qy * vx)
        rx = vx + qw * tx + (qy * tz - qz * ty)
        ry = vy + qw * ty + (qz * tx - qx * tz)
        rz = vz + qw * tz + (qx * ty - qy * tx)
        mx, my, mz = rx + t.x, ry + t.y, rz + t.z

        stamp = self.get_clock().now().to_msg()
        color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.9)
        if str(label) == 'standing':
            color.g = 1.0
        elif str(label) == 'lying':
            color.b = 1.0

        sphere = Marker()
        sphere.header.frame_id = self.marker_map_frame
        sphere.header.stamp = stamp
        sphere.ns = 'person_persistent'
        sphere.id = self._persistent_id
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = float(mx)
        sphere.pose.position.y = float(my)
        sphere.pose.position.z = 0.0
        sphere.pose.orientation.w = 1.0
        sphere.scale = Vector3(x=self.marker_radius, y=self.marker_radius, z=self.marker_radius)
        sphere.color = color

        text = Marker()
        text.header.frame_id = self.marker_map_frame
        text.header.stamp = stamp
        text.ns = 'person_persistent'
        text.id = self._persistent_id + 1
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = float(mx)
        text.pose.position.y = float(my)
        text.pose.position.z = float(self.marker_radius + 0.15)
        text.pose.orientation.w = 1.0
        text.scale = Vector3(x=0.0, y=0.0, z=0.12)
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
        text.text = f"{label} {dist:.2f}m"

        self._persistent_id += 2
        arr = MarkerArray()
        arr.markers.extend([sphere, text])
        self.pub_marker.publish(arr)

    def _publish_marker(self, label, dist):
        """Publica la figura de la persona detectada en RViz2/Foxglove (topico /oak/person_marker).

        La figura es una esfera pequena (marker_radius) en el frame indicado por
        marker_frame, posicionada en la distancia calculada desde el robot.
        Tambien publica un texto con la etiqueta y distancia.
        """
        stamp = self.get_clock().now().to_msg()

        marker = Marker()
        marker.header.frame_id = self.marker_frame
        marker.header.stamp = stamp
        marker.ns = 'person'
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(dist)   # distancia hacia la persona -> +X (hacia adelante del base_link)
        marker.pose.position.y = 0.0
        marker.pose.position.z = 0.0
        marker.scale = Vector3(x=self.marker_radius, y=self.marker_radius, z=self.marker_radius)
        color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.9)
        if str(label) == 'standing':
            color.g = 1.0
        elif str(label) == 'lying':
            color.b = 1.0
        marker.color = color

        text = Marker()
        text.header.frame_id = self.marker_frame
        text.header.stamp = stamp
        text.ns = 'person'
        text.id = 2
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = float(dist)
        text.pose.position.y = 0.0
        text.pose.position.z = float(self.marker_radius + 0.15)
        text.scale = Vector3(x=0.0, y=0.0, z=0.15)
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        text.text = f"{label} {dist:.2f} m"

        arr = MarkerArray()
        arr.markers.append(marker)
        arr.markers.append(text)
        self.pub_marker.publish(arr)
        self.get_logger().info(f'Persona detectada (estabilizada) -> {label} a {dist:.2f} m',
                               throttle_duration_sec=1.0)

    def _publish_marker_clear(self):
        """Elimina la figura cuando no hay persona confirmada."""
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        for mid, mtype in ((1, Marker.SPHERE), (2, Marker.TEXT_VIEW_FACING)):
            marker = Marker()
            marker.header.frame_id = self.marker_frame
            marker.header.stamp = stamp
            marker.ns = 'person'
            marker.id = mid
            marker.type = mtype
            marker.action = Marker.DELETE
            arr.markers.append(marker)
        self.pub_marker.publish(arr)

    # -------------------------------------------------------------- publish
    def _to_imgmsg(self, img, header):
        """Convierte un numpy uint8 BGR (H,W,3) en sensor_msgs/Image.

        No usamos cv_bridge: en este equipo cv_bridge esta compilado contra
        OpenCV 4 y tu cv2 es OpenCV 5, lo que rompe su conversion
        (KeyError: 16). Aqui lo hacemos a mano, sin dependencias.

        OJO: hay que asignar un array.array('B'), NO bytes. El setter generado
        de rclpy valida 'bytes' elemento a elemento (all(isinstance(v, int)...))
        y eso cuesta ~80 ms por frame de 640x640. Con array.array usa el camino
        rapido (~0.3 ms).
        """
        arr = np.ascontiguousarray(img, dtype=np.uint8)
        msg = Image()
        msg.header = header
        msg.height = int(arr.shape[0])
        msg.width = int(arr.shape[1])
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = int(arr.shape[1] * arr.shape[2])
        msg.data = array.array('B', arr.tobytes())
        return msg

    def _publish(self, detections, rgb_frame):
        msg = Detection2DArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = OPTICAL_FRAME

        annotated = None
        if rgb_frame is not None and self.pub_img is not None:
            annotated = rgb_frame.getCvFrame()

        fx = self.input_size / (2.0 * np.tan(np.radians(self.hfov) / 2.0))
        fy = self.input_size / (2.0 * np.tan(np.radians(self.vfov) / 2.0))

        for det in detections:
            x1, y1, x2, y2 = det['bbox']
            u = (x1 + x2) / 2.0
            v = (y1 + y2) / 2.0

            dist = self._distance_at(u, v)
            if dist is None or not (self.min_dist < dist < self.max_dist):
                continue   # sin profundidad valida -> no publicamos la caja

            d = Detection2D()
            d.header = msg.header
            d.bbox.center.position.x = float(u)
            d.bbox.center.position.y = float(v)
            d.bbox.size_x = float(x2 - x1)
            d.bbox.size_y = float(y2 - y1)

            hyp = ObjectHypothesisWithPose()
            name = self.class_names[det['class_id']] if det['class_id'] < len(self.class_names) \
                else str(det['class_id'])
            hyp.hypothesis.class_id = name
            hyp.hypothesis.score = det['score']
            # Posicion 3D aproximada (modelo pinhole) en el frame optico de la camara.
            hyp.pose.pose.position.x = float((u - self.input_size / 2.0) * dist / fx)
            hyp.pose.pose.position.y = float((v - self.input_size / 2.0) * dist / fy)
            hyp.pose.pose.position.z = float(dist)          # <-- DISTANCIA camara->persona
            hyp.pose.pose.orientation.w = 1.0
            d.results.append(hyp)
            msg.detections.append(d)

            self.get_logger().info(
                f'{name} {det["score"]:.2f} -> distancia {dist:.2f} m',
                throttle_duration_sec=1.0)

            if annotated is not None:
                color = (0, 255, 0) if name == 'standing' else (0, 0, 255)
                cv2.rectangle(annotated, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
                cv2.putText(annotated, f'{name} {dist:.2f}m', (int(x1), int(y1) - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        self.pub_det.publish(msg)

        if annotated is not None and self.pub_img is not None:
            self.pub_img.publish(self._to_imgmsg(annotated, msg.header))

        # --------------------- integracion RViz2: persona confirmada ------
        # Criterio: 4 detecciones consecutivas con la misma distancia
        # (en rango -person_dist_tol .. +person_dist_tol). Hasta que no se
        # confirme, NO se publica la figura en Rviz2.
        best_det = None
        best_dist = None
        for det in detections:
            x1, y1, x2, y2 = det['bbox']
            u = (x1 + x2) / 2.0
            v = (y1 + y2) / 2.0
            dist = self._distance_at(u, v)
            if dist is None or not (self.min_dist < dist < self.max_dist):
                continue
            if best_det is None or det['score'] > best_det['score']:
                best_det, best_dist = det, dist

        if best_det is None:
            # no hay persona valida -> limpiar
            if self.stable_n > 0 or self.stable_dist is not None:
                self.stable_n = 0
                self.stable_dist = None
                self.stable_det = None
                self._publish_marker_clear()
        else:
            dist_now = best_dist
            if self.stable_n == 0 or abs(dist_now - self.stable_dist) > self.person_dist_tol:
                self.stable_n = 1
                self.stable_dist = dist_now
            else:
                self.stable_n += 1
            self.stable_det = best_det
            if self.stable_n >= int(self.person_confirm_frames):
                cls_idx = int(best_det['class_id'])
                cls_name = self.class_names[cls_idx] if cls_idx < len(self.class_names) else str(best_det['class_id'])
                self._publish_marker(cls_name, dist_now)
                # Guardar en CSV y marcador persistente solo al confirmar (evita spam)
                if self.stable_n == int(self.person_confirm_frames):
                    self._publish_persistent_marker(cls_name, dist_now)
                    x1, y1, x2, y2 = best_det['bbox']
                    u = (x1 + x2) / 2.0
                    v = (y1 + y2) / 2.0
                    fx = self.input_size / (2.0 * np.tan(np.radians(self.hfov) / 2.0))
                    fy = self.input_size / (2.0 * np.tan(np.radians(self.vfov) / 2.0))
                    x_m = float((u - self.input_size / 2.0) * dist_now / fx)
                    y_m = float((v - self.input_size / 2.0) * dist_now / fy)
                    z_m = float(dist_now)
                    self._log_detection_csv(cls_name, best_det.get('score', 0.0), dist_now, x_m, y_m, z_m, self.marker_frame)

    # ------------------------------------------------------------- shutdown
    def destroy_node(self):
        try:
            if self.pipeline is not None:
                self.pipeline.stop()
        except Exception:
            pass
        try:
            if self._csv_file is not None:
                self._csv_file.flush()
                self._csv_file.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PostureDetector()
    except Exception as exc:  # noqa: BLE001
        print(f'[oak_d_detect] No se pudo iniciar la OAK-D: {exc}')
        print('[oak_d_detect] Revisa que la camara este conectada y que no la este '
              'usando otro proceso (p. ej. depthai_ros_driver_v3).')
        if rclpy.ok():
            rclpy.shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
