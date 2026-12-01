#!/usr/bin/env python3
"""Analiza los CSV del live_logger y produce métricas listas para el informe.

Uso:
    python3 analyze_log.py ~/oak_pruebas/*.csv
    python3 analyze_log.py ~/oak_pruebas/*.csv --markdown > resultados.md

Métricas que imprime:
  1) Por postura REAL: frames, detecciones, % standing/lying/NONE, confianza media.
  2) Matriz de confusión (real x predicho).
  3) Exactitud suponiendo: pie/sentado -> standing ; acostado -> lying (Opción A).
  4) Error de distancia si se pasó --dist en el registrador.
"""

import argparse
import collections
import csv
import glob
import os

# Mapeo de la etiqueta REAL a la clase esperada en la Opción A
ESPERADO = {
    'pie': 'standing', 'standing': 'standing', 'de_pie': 'standing',
    'sentado': 'standing', 'sitting': 'standing',
    'acostado': 'lying', 'lying': 'lying', 'caido': 'lying',
}

CLASES = ['standing', 'lying', 'NONE']


def esperado_de(label):
    key = label.strip().lower()
    if key in ESPERADO:
        return ESPERADO[key]
    for k, v in ESPERADO.items():
        if k in key:
            return v
    return None


def load(paths):
    rows = []
    for p in paths:
        with open(p, newline='') as f:
            r = list(csv.DictReader(f))
        for x in r:
            x['_file'] = os.path.basename(p)
        rows += r
    return rows


def mejor_por_frame(rows):
    """Una prediccion por frame: la de mayor confianza (NONE si no hay)."""
    best = {}
    for r in rows:
        f = (r['_file'], r['frame'])
        if f not in best:
            best[f] = r
            continue
        actual = best[f]
        conf_nueva = float(r['conf']) if r['conf'] else -1.0
        conf_actual = float(actual['conf']) if actual['conf'] else -1.0
        if conf_nueva > conf_actual:
            best[f] = r
    return list(best.values())


def fmt(v, n=1):
    return f'{v:.{n}f}' if isinstance(v, float) else str(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('logs', nargs='+', help='CSV o glob (ej: ~/oak_pruebas/*.csv)')
    ap.add_argument('--markdown', action='store_true', help='tablas en Markdown')
    args = ap.parse_args()

    paths = []
    for p in args.logs:
        paths += sorted(glob.glob(os.path.expanduser(p)))
    paths = sorted(set(paths))
    if not paths:
        raise SystemExit('No se encontraron CSV')

    rows = load(paths)
    frames = mejor_por_frame(rows)
    labels = sorted({r['label_real'] for r in rows})

    if args.markdown:
        print('| Postura real | Frames | Con det. | standing | lying | sin det. | Conf. media | Dist. media (m) |\n')
        print('|---|---:|---:|---:|---:|---:|---:|---:|')
    else:
        print('=' * 96)
        print('RESUMEN POR POSTURA REAL')
        print('=' * 96)
        print(f"{'real':12s} {'frames':>7s} {'condet':>7s} {'standing':>9s} "
              f"{'lying':>7s} {'nodet':>6s} {'conf':>6s} {'dist_m':>7s}")
        print('-' * 96)

    confusion = {}
    aciertos = 0
    total_con_esperado = 0

    for lab in labels:
        rs = [r for r in frames if r['label_real'] == lab]
        cnt = collections.Counter(r['clase'] for r in rs)
        n = len(rs)
        condet = n - cnt['NONE']
        confs = [float(r['conf']) for r in rs if r['conf']]
        dists = [float(r['dist_m']) for r in rs if r['dist_m']]
        conf_med = sum(confs) / len(confs) if confs else 0.0
        dist_med = sum(dists) / len(dists) if dists else 0.0
        confusion[lab] = cnt

        esp = esperado_de(lab)
        if esp:
            aciertos += cnt[esp]
            total_con_esperado += condet

        pct = lambda k: (100.0 * cnt[k] / n) if n else 0.0
        if args.markdown:
            print(f'| {lab} | {n} | {condet} | {cnt["standing"]} ({fmt(pct("standing"))}%) | '
                  f'{cnt["lying"]} ({fmt(pct("lying"))}%) | {cnt["NONE"]} ({fmt(pct("NONE"))}%) | '
                  f'{fmt(conf_med, 2)} | {fmt(dist_med, 2)} |')
        else:
            print(f'{lab:12s} {n:7d} {condet:7d} {cnt["standing"]:9d} '
                  f'{cnt["lying"]:7d} {cnt["NONE"]:6d} {conf_med:6.2f} {dist_med:7.2f}')

    print()

    # Matriz de confusion
    if args.markdown:
        print('\n### Matriz de confusión (real × predicho)\n')
        print('| real \\ predicho | ' + ' | '.join(CLASES) + ' |\n')
        print('|---|' + '---:|' * len(CLASES))
    else:
        print('MATRIZ DE CONFUSIÓN (filas=real, columnas=predicho)')
        print('-' * 60)
        print(f"{'':12s}" + ''.join(f'{c:>12s}' for c in CLASES))

    for lab in labels:
        cnt = confusion[lab]
        vals = [cnt[c] for c in CLASES]
        if args.markdown:
            print(f'| {lab} | ' + ' | '.join(str(v) for v in vals) + ' |')
        else:
            print(f'{lab:12s}' + ''.join(f'{v:12d}' for v in vals))

    if total_con_esperado:
        acc = 100.0 * aciertos / total_con_esperado
        print()
        print(f'EXACTITUD (con deteccion, esperado Opción A): '
              f'{aciertos}/{total_con_esperado} = {fmt(acc, 1)}%')

    # Error de distancia
    pairs = [(float(r['dist_real_m']), float(r['dist_m']))
             for r in frames
             if r['dist_real_m'] and float(r['dist_real_m']) > 0 and r['dist_m']]
    if pairs:
        errs = [abs(real - med) for real, med in pairs]
        rmse = (sum(e * e for e in errs) / len(errs)) ** 0.5
        print()
        print(f'DISTANCIA: n={len(pairs)}  MAE={fmt(sum(errs)/len(errs), 3)} m  '
              f'RMSE={fmt(rmse, 3)} m  max={fmt(max(errs), 3)} m')

    print(f'\nArchivos analizados: {len(paths)} | frames totales: {len(frames)}')


if __name__ == '__main__':
    main()
