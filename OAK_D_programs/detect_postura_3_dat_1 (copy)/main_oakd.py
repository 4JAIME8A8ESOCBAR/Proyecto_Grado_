import depthai as dai
import cv2
import numpy as np

# 1. Definir la ruta local de tu archivo .blob
blob_path = "best.blob"

# 2. Configurar las etiquetas de clase de nuestro modelo consolidado
label_map = ["standing", "lying"]

# 3. Crear el pipeline de DepthAI
pipeline = dai.Pipeline()

# Configurar la cámara a color de la OAK-D
cam_rgb = pipeline.create(dai.node.ColorCamera)
cam_rgb.setPreviewSize(640, 640)
cam_rgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
cam_rgb.setInterleaved(False)
cam_rgb.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)

# Configurar la red de detección neuronal tipo YOLO
detection_nn = pipeline.create(dai.node.YoloDetectionNetwork)
detection_nn.setBlobPath(blob_path)
detection_nn.setConfidenceThreshold(0.5)
detection_nn.setNumClasses(2)
detection_nn.setCoordinateSize(4)

# Parámetros específicos de la arquitectura YOLOv8
detection_nn.setAnchors([])
detection_nn.setAnchorMasks({})
detection_nn.setIouThreshold(0.45)

# Enlazar la vista previa de la cámara con la entrada de la red neuronal
cam_rgb.preview.link(detection_nn.input)

# Crear salidas hacia el Host (tu PC)
xout_rgb = pipeline.create(dai.node.XLinkOut)
xout_rgb.setStreamName("rgb")
cam_rgb.preview.link(xout_rgb.input)

xout_nn = pipeline.create(dai.node.XLinkOut)
xout_nn.setStreamName("detections")
detection_nn.out.link(xout_nn.input)

# 4. Iniciar el dispositivo OAK-D y ejecutar el bucle principal
with dai.Device(pipeline) as device:
    q_rgb = device.getOutputQueue(name="rgb", maxSize=4, blocking=False)
    q_det = device.getOutputQueue(name="detections", maxSize=4, blocking=False)

    print("Cámara OAK-D iniciada con éxito. Presiona 'q' en la ventana para salir.")

    while True:
        in_rgb = q_rgb.get()
        in_det = q_det.get()

        if in_rgb is not None:
            frame = in_rgb.getCvFrame()
            height, width = frame.shape[:2]

            # Dibujar detecciones recibidas de la OAK-D
            if in_det is not None:
                detections = in_det.detections
                for detection in detections:
                    # Escalar coordenadas normalized a píxeles de la ventana
                    x1 = int(detection.xmin * width)
                    y1 = int(detection.ymin * height)
                    x2 = int(detection.xmax * width)
                    y2 = int(detection.ymax * height)

                    label_id = int(detection.label)
                    label = label_map[label_id] if label_id < len(label_map) else f"Clase {label_id}"
                    confidence = detection.confidence * 100

                    # Dibujar bounding box y etiqueta
                    color = (0, 255, 0) if label_id == 0 else (0, 0, 255) # Verde=Standing, Rojo=Lying
                    cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                    cv2.putText(frame, f"{label} {confidence:.1f}%", (x1, y1 - 10), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

            # Mostrar el frame en pantalla
            cv2.imshow("Deteccion de Postura OAK-D", frame)

        if cv2.waitKey(1) == ord('q'):
            break

cv2.destroyAllWindows()
