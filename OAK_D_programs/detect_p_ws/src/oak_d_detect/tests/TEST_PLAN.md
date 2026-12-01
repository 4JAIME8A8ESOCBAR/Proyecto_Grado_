# Protocolo de pruebas en vivo — `oak_d_detect` (Opción A)

**Objetivo:** verificar y documentar el funcionamiento del modelo `standing`/`lying`
en la OAK-D en condiciones reales, usando la cámara en vivo en la Raspberry Pi 5.

**Recordatorio de la Opción A:** el modelo tiene 2 clases. Una persona **sentada
debe salir como `standing`** (`sitting` fue fusionado con `standing` en el
entrenamiento). Si sale `lying`, es una confusión a documentar.

---

## 0. Precondiciones

- Nodo compilado y corriendo en la Pi (ver README §4).
- Cámara conectada por **USB 3** y sin otro proceso que la use.
- Persona de prueba a la vista, con buena iluminación.
- Cinta métrica para las distancias.
- Scripts `live_logger.py` y `analyze_log.py` en la Pi (vienen en `tests/`).

## 1. Procedimiento general (3 terminales)

**Terminal A — el nodo:**
```bash
cd ~/Documents/Proyecto_Grado_/robot_ws
source install/setup.bash
ros2 launch oak_d_detect oak_d_detect.launch.py
```

**Terminal B — el registrador** (uno por prueba):
```bash
cd ~/Documents/Proyecto_Grado_/robot_ws/src/oak_d_detect/tests
mkdir -p ~/oak_pruebas
python3 live_logger.py --label pie --dist 1.5 --duration 60 --out ~/oak_pruebas/p1_pie_r1.csv
```

**Terminal C — evidencia adicional (opcional pero recomendada):**
```bash
# grabar los topics para poder reproducir/documentar luego
ros2 bag record -o ~/oak_pruebas/bag_p1 /oak/nn/detections /oak/rgb/image_annotated

# guardar un frame anotado como imagen
python3 ~/snap.py     # el script de la respuesta anterior
```

Al terminar, analizar:
```bash
python3 analyze_log.py '~/oak_pruebas/p1_*.csv'
python3 analyze_log.py '~/oak_pruebas/p1_*.csv' --markdown > ~/oak_pruebas/tabla_p1.md
```

---

## 2. Matriz de pruebas

| ID | Prueba | Postura real | Distancia | Duración | Rep. | Métrica principal | Resultado esperado |
|---|---|---|---|---|---|---|---|
| **P1** | Estabilidad estática | `pie`, `sentado`, `acostado` | 1.5 m fijo | 60 s c/u | 3 | % `standing`/`lying`/`NONE` | pie y sentado → `standing`; acostado → `lying` |
| **P2** | Exactitud de distancia | `pie` | 0.5, 1.0, 1.5, 2.0, 3.0 m | 20 s c/u | 2 | MAE / RMSE vs cinta | MAE < 0.15 m |
| **P3** | Transiciones | pie → sentado → acostado → pie | 1.5 m | 15 s c/u | 2 | latencia de cambio; persistencia de `lying` | la clase sigue a la postura en < 2 s |
| **P4** | Múltiples personas | 2 personas (1 pie, 1 acostada) | 1.5–2 m | 30 s | 2 | nº de cajas, clases por persona | 2 detecciones simultáneas |
| **P5** | Iluminación | `pie`, `acostado` | 1.5 m | 30 s c/u | 1 | tasa de detección, confianza media | luz tenue baja la confianza, no la clase |
| **P6** | Rendimiento | — | — | 30 s | 1 | `ros2 topic hz` | ~7 Hz detecciones |

> P1 y P2 son **obligatorias** para el informe; P3–P6 son complementarias.

---

## 3. Detalle de cada prueba

### P1 — Estabilidad estática (la más importante para el problema actual)

Para cada postura, 3 repeticiones de 60 s:

```bash
python3 live_logger.py --label pie       --dist 1.5 --duration 60 --out ~/oak_pruebas/p1_pie_r1.csv
python3 live_logger.py --label sentado   --dist 1.5 --duration 60 --out ~/oak_pruebas/p1_sentado_r1.csv
python3 live_logger.py --label acostado  --dist 1.5 --duration 60 --out ~/oak_pruebas/p1_acostado_r1.csv
# repetir con _r2 y _r3
```

Qué mirar en `analyze_log.py`:
- Fila `pie`: casi todo en columna `standing`. Si aparece `lying`, está el fallo.
- Fila `sentado`: debería ser `standing` (Opción A). Si sale `lying`, **es el error que reportaste**.
- Fila `acostado`: casi todo en `lying`.
- Columna `NONE`: mide falsos negativos (persona presente pero sin detección).

### P2 — Exactitud de distancia

Medir con cinta desde el sensor (no desde el borde de la cámara) y pasar el valor real con `--dist`:

```bash
python3 live_logger.py --label pie --dist 0.5 --duration 20 --out ~/oak_pruebas/p2_050.csv
python3 live_logger.py --label pie --dist 1.0 --duration 20 --out ~/oak_pruebas/p2_100.csv
python3 live_logger.py --label pie --dist 1.5 --duration 20 --out ~/oak_pruebas/p2_150.csv
python3 live_logger.py --label pie --dist 2.0 --duration 20 --out ~/oak_pruebas/p2_200.csv
python3 live_logger.py --label pie --dist 3.0 --duration 20 --out ~/oak_pruebas/p2_300.csv
```

El analizador imprime `MAE` y `RMSE` agrupados por distancia real.

### P3 — Transiciones

Un solo CSV con la secuencia (cambia de postura sin detener el registrador):

```bash
python3 live_logger.py --label transicion --dist 1.5 --duration 60 --out ~/oak_pruebas/p3.csv
```

Cronómetro: 0–15 s pie · 15–30 s sentado · 30–45 s acostado · 45–60 s pie.
Para el informe, grafica `clase` vs `t_s`: se ve si `lying` "se queda pegado" al volver a estar de pie.

### P4 / P5 / P6

- **P4:** dos personas en el encuadre; revisa `n_det = 2` y las clases de cada una.
- **P5:** repite P1 con luz tenue y con contraluz; compara confianza media.
- **P6:** `ros2 topic hz /oak/nn/detections` y `ros2 topic bw /oak/rgb/image_annotated`.

---

## 4. Checklist de evidencia para el informe

Guarda en `~/oak_pruebas/`:

- [ ] CSVs de P1 (9 archivos: 3 posturas × 3 repeticiones)
- [ ] CSVs de P2 (5 distancias)
- [ ] CSV de P3 (transiciones)
- [ ] `tabla_p1.md`, `tabla_p2.md` (salida `--markdown` del analizador)
- [ ] Capturas anotadas (`oak_snapshot.jpg`) de cada postura
- [ ] `ros2 bag` de al menos una repetición de P1
- [ ] Salida de `ros2 topic hz` (P6)

Con eso puedes reportar: **exactitud por postura, matriz de confusión, error de
distancia (MAE/RMSE), tasa de detección, confianza y ritmo (fps)**.

---

## 5. Limitaciones a mencionar en el informe

- El modelo solo distingue 2 clases; **`sitting` no es una salida posible** (Opción A).
- Los fps (~7) los limita la OAK-D (RVC2), no la Raspberry Pi.
- La profundidad se lee en el centro de la caja: posturas muy inclinadas pueden
  dar una distancia menos representativa.
- `ros2 bag` de imágenes genera archivos grandes (~30 MB/min a 640×640).
