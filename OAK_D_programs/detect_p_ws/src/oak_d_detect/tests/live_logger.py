#!/usr/bin/env python3
"""Registra las detecciones del nodo oak_d_detect a CSV para pruebas en vivo.

Se suscribe a /oak/nn/detections y escribe UNA FILA por frame (o varias si hay
varias personas). Cuando no hay deteccion escribe 'clase=NONE' — eso es clave
para medir falsos negativos.

Uso (con el launch del nodo corriendo en otra terminal):
    python3 live_logger.py --label pie --dist 1.5 --duration 60 --out ~/oak_pruebas/pie.csv

Etiquetas sugeridas (deben coincidir con la postura REAL):
    pie / standing      -> se espera prediccion 'standing'
    sentado / sitting   -> se espera prediccion 'standing'  (Opción A)
    acostado / lying    -> se espera prediccion 'lying'
"""

import argparse
import csv
import os
import time

import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray


class LiveLogger(Node):
    def __init__(self, out_path, label, dist_real, duration):
        super().__init__('oak_live_logger')

        folder = os.path.dirname(out_path) or '.'
        os.makedirs(folder, exist_ok=True)
        self.csv = open(out_path, 'w', newline='')
        self.writer = csv.writer(self.csv)
        self.writer.writerow([
            'frame', 't_s', 'label_real', 'dist_real_m', 'clase', 'conf',
            'dist_m', 'x_m', 'y_m', 'cx', 'cy', 'w', 'h', 'n_det',
        ])

        self.label = label
        self.dist_real = dist_real
        self.duration = duration
        self.t0 = None
        self.frame = 0
        self.stopped = False

        self.create_subscription(Detection2DArray, '/oak/nn/detections', self.cb, 50)
        self.timer = self.create_timer(0.5, self.tick)
        self.get_logger().info(
            f'Grabando "{label}" {duration}s -> {out_path} (dist_real={dist_real} m)')

    def cb(self, msg):
        if self.t0 is None:
            self.t0 = time.time()
        t = time.time() - self.t0
        n = len(msg.detections)

        if n == 0:
            # Falso negativo: no hubo deteccion en este frame
            self.writer.writerow([
                self.frame, f'{t:.3f}', self.label, self.dist_real,
                'NONE', '', '', '', '', '', '', '', '', 0,
            ])
        else:
            for d in msg.detections:
                # results[0] ES el ObjectHypothesisWithPose:
                #   .hypothesis.class_id / .score   -> clase y confianza
                #   .pose.pose.position             -> distancia (z) y x,y
                res = d.results[0]
                hyp = res.hypothesis
                pos = res.pose.pose.position
                self.writer.writerow([
                    self.frame, f'{t:.3f}', self.label, self.dist_real,
                    hyp.class_id, f'{hyp.score:.3f}', f'{pos.z:.3f}',
                    f'{pos.x:.3f}', f'{pos.y:.3f}',
                    f'{d.bbox.center.position.x:.1f}',
                    f'{d.bbox.center.position.y:.1f}',
                    f'{d.bbox.size_x:.1f}', f'{d.bbox.size_y:.1f}', n,
                ])

        self.frame += 1
        self.csv.flush()

    def tick(self):
        if (not self.stopped and self.duration > 0 and self.t0 is not None
                and time.time() - self.t0 >= self.duration):
            self.stopped = True
            self.get_logger().info(f'Listo: {self.frame} frames guardados')
            if rclpy.ok():
                rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', default='prueba', help='postura REAL')
    ap.add_argument('--dist', type=float, default=0.0, help='distancia real medida (m)')
    ap.add_argument('--duration', type=float, default=60.0, help='segundos')
    ap.add_argument('--out', default=os.path.expanduser('~/oak_pruebas/log.csv'))
    args = ap.parse_args()

    rclpy.init()
    node = LiveLogger(args.out, args.label, args.dist, args.duration)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info(f'Interrumpido: {node.frame} frames guardados')
    finally:
        node.csv.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
