"""Actividad 13. Enseñanza y repetición de poses (guardadas en poses.yaml).

Comandos:
  mover q1 q2 q3 q4 q5     ir a una configuración [°]
  jog <art> <delta>        mover una articulación, ej. "jog codo -5"
  guardar <nombre>         guardar la configuración actual
  lista                    ver las poses guardadas
  borrar <nombre>          eliminar una pose
  tiempo <s>               tiempo de transición entre poses
  reproducir [veces]       reproducir en el orden registrado
  detener                  detener la reproducción
  segura                   ir a la pose segura
  salir
"""

import threading


from lab5_pincher import config
from lab5_pincher._util import fmt, joint_index, run_main
from lab5_pincher.robot_io import LimitError, parse_q


class Ensenanza:
    def __init__(self, io):
        self.io = io
        data = config.load('poses.yaml')
        self.tiempo = float(data.get('tiempo_transicion_s', 2.0))
        self.poses = [{'nombre': p['nombre'], 'q_deg': [float(v) for v in p['q_deg']]}
                      for p in data.get('poses', [])]
        self.stop = threading.Event()
        self.hilo = None

    def guardar_archivo(self):
        config.save('poses.yaml', {'tiempo_transicion_s': self.tiempo, 'poses': self.poses},
                    'Poses de la Actividad 13 [grados]')

    def reproduciendo(self):
        return self.hilo is not None and self.hilo.is_alive()

    def _reproducir(self, veces):
        try:
            for _ in range(veces):
                for p in self.poses:
                    if self.stop.is_set():
                        print('\nReproducción detenida.')
                        return
                    print(f'\n  -> {p["nombre"]} {fmt(p["q_deg"])}')
                    self.io.move_to(p['q_deg'], self.tiempo, stop=self.stop)
            print('\nReproducción terminada.')
        except LimitError as exc:
            print(f'\nPose rechazada: {exc}')

    def comando(self, txt):
        partes = txt.split()
        if not partes:
            return True
        cmd, resto = partes[0].lower(), partes[1:]
        moviendo = cmd in ('mover', 'jog', 'segura', 'reproducir')
        if moviendo and self.reproduciendo():
            print('  Hay una reproducción en curso: usa "detener" primero.')
            return True
        if cmd == 'mover':
            self.io.move_to(parse_q(' '.join(resto)))
        elif cmd == 'jog':
            i = joint_index(resto[0])
            q = self.io.last_command()
            q[i] += float(resto[1])
            self.io.move_to(q)
        elif cmd == 'guardar':
            nombre = ' '.join(resto) or f'pose_{len(self.poses) + 1}'
            # Se guarda la pose comandada: así repetir no acumula la corrección de cero.
            self.io.settle(0.3, 0.2)
            q = self.io.last_command()
            self.poses = [p for p in self.poses if p['nombre'] != nombre]
            self.poses.append({'nombre': nombre, 'q_deg': [round(float(v), 2) for v in q]})
            self.guardar_archivo()
            print(f'  Guardada "{nombre}" {fmt(q)} ({len(self.poses)} poses)')
        elif cmd == 'lista':
            for k, p in enumerate(self.poses, start=1):
                print(f'  {k}. {p["nombre"]}: {fmt(p["q_deg"])}')
            print(f'  tiempo de transición: {self.tiempo} s')
        elif cmd == 'borrar':
            nombre = ' '.join(resto)
            self.poses = [p for p in self.poses if p['nombre'] != nombre]
            self.guardar_archivo()
        elif cmd == 'tiempo':
            self.tiempo = max(0.3, float(resto[0]))
            self.guardar_archivo()
            print(f'  tiempo de transición = {self.tiempo} s')
        elif cmd == 'reproducir':
            if len(self.poses) < 2:
                print('  Guarda al menos dos poses (la guía pide ocho).')
                return True
            veces = int(resto[0]) if resto else 1
            self.stop.clear()
            self.hilo = threading.Thread(target=self._reproducir, args=(veces,), daemon=True)
            self.hilo.start()
        elif cmd == 'detener':
            self.stop.set()
        elif cmd == 'segura':
            self.io.go_safe()
        elif cmd == 'salir':
            self.stop.set()
            if self.hilo:
                self.hilo.join(timeout=5)
            return False
        else:
            print(__doc__)
        return True


def main():
    def body(io):
        print(__doc__)
        e = Ensenanza(io)
        print(f'{len(e.poses)} poses cargadas de {config.data_dir() / "poses.yaml"}')
        seguir = True
        while seguir:
            try:
                seguir = e.comando(input('ensenanza> ').strip())
            except (ValueError, IndexError, LimitError) as exc:
                print(f'  {exc}')
        io.go_safe()

    run_main(body, 'lab5_act13')


if __name__ == '__main__':
    main()
