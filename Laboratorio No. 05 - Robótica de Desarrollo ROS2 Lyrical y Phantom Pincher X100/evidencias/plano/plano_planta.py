"""Plano de planta del puesto del PhantomX Pincher, estilo mano alzada.

Huellas tomadas del URDF del KIT (phantomx_pincher.urdf) proyectadas sobre la
mesa, en el frame de la base del brazo (origen = eje de la base). Alcance y
zona de dibujo con las medidas reales (Actividades 3, 6 y 14).
    python3 plano_planta.py   ->  plano_planta.png
"""
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Wedge

ALCANCE = 105 + 104 + 115          # mm, brazo extendido en horizontal
BASE_LIM = 145                      # límite seguro de la base [°]

with plt.xkcd(scale=0.6, length=120, randomness=2):
    fig, ax = plt.subplots(figsize=(11, 8.5))
    rect = lambda x0, x1, y0, y1, **k: ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, **k))  # noqa: E731

    rect(-122, 432, -180, 180, fill=False, lw=2)                        # placa base del KIT
    ax.text(300, 160, 'placa base del KIT', fontsize=10)
    for y0, y1, nom in ((78, 178, 'caneca\nlateral izq.'), (-178, -78, 'caneca\nlateral der.')):
        rect(-88, 60, y0, y1, fill=False, lw=1.5)
        ax.text(-80, (y0 + y1) / 2, nom, fontsize=9, va='center')
    for y0, y1, nom in ((5, 180, 'caneca\nfrontal izq.'), (-180, -5, 'caneca\nfrontal der.')):
        rect(118, 270, y0, y1, fill=False, lw=1.5)
        ax.text(200, (y0 + y1) / 2, nom, fontsize=9, va='center')
    ax.add_patch(Circle((96, 0), 73, fill=False, lw=1.5, ls='--'))
    ax.text(40, -95, 'zona de recolección\nØ146', fontsize=9)
    rect(-50, 23, -33, 33, fill=True, color='0.85', lw=1.5)               # caja de la base
    rect(-98, -31, -31, 31, fill=False, lw=1)                            # bomba de aire
    ax.text(-118, -48, 'bomba', fontsize=8)
    for x0 in (-122, 412):
        rect(x0, x0 + 20, -68, 68, fill=False, lw=1)                     # manijas
    ax.text(-120, 75, 'manija', fontsize=8)
    ax.text(395, 75, 'manija', fontsize=8)

    ax.add_patch(Circle((0, 0), ALCANCE, fill=False, lw=1.5, color='tab:blue'))
    ax.text(230, -255, f'alcance máx. {ALCANCE} mm\n(brazo horizontal)', color='tab:blue', fontsize=9)
    ax.add_patch(Wedge((0, 0), 120, BASE_LIM, 360 - BASE_LIM, color='tab:red', alpha=0.25))
    ax.text(-320, 40, f'base fuera de ±{BASE_LIM}°', color='tab:red', fontsize=9)
    rect(150, 210, -30, 30, fill=False, lw=2, color='tab:green')         # Act. 14
    ax.text(150, 36, 'trazo Act. 14  60×60, z=150', color='tab:green', fontsize=8)

    ax.annotate('', (90, 0), (0, 0), arrowprops=dict(arrowstyle='->', lw=2, color='tab:red'))
    ax.annotate('', (0, 90), (0, 0), arrowprops=dict(arrowstyle='->', lw=2, color='tab:green'))
    ax.text(92, 4, '$x_0$', color='tab:red', fontsize=12)
    ax.text(4, 92, '$y_0$', color='tab:green', fontsize=12)
    ax.plot(0, 0, 'ko')

    ax.annotate('', (-122, -205), (432, -205), arrowprops=dict(arrowstyle='<->'))
    ax.text(140, -222, '554', ha='center')
    ax.annotate('', (455, -180), (455, 180), arrowprops=dict(arrowstyle='<->'))
    ax.text(462, 0, '360', va='center')

    ax.set_aspect('equal')
    ax.set_xlim(-340, 500)
    ax.set_ylim(-340, 340)
    ax.set_xlabel('x [mm]')
    ax.set_ylabel('y [mm]')
    ax.set_title('Plano de planta — PhantomX Pincher X100 (vista superior)')
    fig.tight_layout()
    fig.savefig(Path(__file__).with_name('plano_planta.png'), dpi=150)
