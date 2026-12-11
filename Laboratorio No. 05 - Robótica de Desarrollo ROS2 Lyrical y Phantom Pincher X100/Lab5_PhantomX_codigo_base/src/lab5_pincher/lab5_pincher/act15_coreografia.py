"""Actividad 15. Coreografía robótica sincronizada con la canción.

    ros2 run lab5_pincher act15_coreografia --prueba            # valida y grafica, no mueve
    ros2 run lab5_pincher act15_coreografia --audio cancion.mp3 # ejecuta con la música

Lee coreografia.yaml de la carpeta de datos (~/lab5_datos). El audio se
reproduce con ffplay (paquete ffmpeg) en el mismo instante en que arranca la
trayectoria; si se desfasa, ajusta retraso_audio_s en el YAML.
"""

import argparse
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np

from lab5_pincher import config, plotting
from lab5_pincher._util import run_main
from lab5_pincher.config import NOMBRES
from lab5_pincher.coreografia import resumen, validar


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--archivo', default=None, help='YAML de la coreografía')
    ap.add_argument('--audio', default=None, help='archivo de audio a reproducir')
    ap.add_argument('--prueba', action='store_true', help='solo validar y graficar')
    args = ap.parse_args()

    if args.archivo:
        import yaml
        data = yaml.safe_load(Path(args.archivo).read_text(encoding='utf-8'))
    else:
        data = config.load('coreografia.yaml')
    lim = config.load('limites.yaml')
    lower = np.array(lim['limite_inferior_deg'], dtype=float)
    upper = np.array(lim['limite_superior_deg'], dtype=float)
    safe = np.array(lim['pose_segura_deg'], dtype=float)
    t, Q, errores, avisos = validar(data, lower, upper, safe, float(lim.get('frecuencia_hz', 50)))
    for a in avisos:
        print(f'AVISO: {a}')
    if errores:
        print('La coreografía no se puede ejecutar:')
        for e in errores:
            print(f'  - {e}')
        return
    dur, rango = resumen(t, Q)
    print(f'Coreografía válida: {dur:.1f} s, {len(data["keyframes"])} keyframes.')
    print('Recorrido por articulación: '
          + ', '.join(f'{n} {r:.0f}°' for n, r in zip(NOMBRES, rango)))
    out = config.results_dir('act15')
    plotting.deseado_vs_medido(t, Q, Q, out / 'coreografia_plan.png', 'Coreografía planeada')
    if args.prueba:
        print(f'Gráfica del plan en {out}')
        return

    audio = args.audio or data.get('audio') or ''
    retraso = float(data.get('retraso_audio_s', 0.0))

    def body(io):
        io.go_safe()
        reproductor = None
        if audio and not shutil.which('ffplay'):
            print('No está ffplay (sudo apt install ffmpeg): se ejecuta sin audio.')
        for k in (3, 2, 1):
            print(f'{k}...')
            time.sleep(1)
        try:
            if audio and shutil.which('ffplay'):
                reproductor = subprocess.Popen(
                    ['ffplay', '-nodisp', '-autoexit', '-loglevel', 'quiet', audio])
                if retraso > 0:
                    time.sleep(retraso)
            print('¡Arranca!')
            log = io.run(t, Q)
        finally:
            if reproductor is not None:
                reproductor.terminate()
        io.go_safe()
        log.save_csv(out / 'coreografia.csv')
        tl, qd, qm = log.arrays()
        plotting.deseado_vs_medido(tl, qd, qm, out / 'coreografia.png', 'Coreografía ejecutada')
        print(f'Duración real {tl[-1]:.1f} s. Resultados en {out}')

    run_main(body, 'lab5_act15')


if __name__ == '__main__':
    main()
