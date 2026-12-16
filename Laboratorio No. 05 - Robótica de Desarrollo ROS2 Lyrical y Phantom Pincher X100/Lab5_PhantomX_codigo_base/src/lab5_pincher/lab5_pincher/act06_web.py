"""Actividad 6 con interfaz web: límites seguros con sliders.

Abre http://localhost:8091 en el navegador. Cada slider mueve UNA articulación
con trayectoria interpolada; los botones marcan el valor actual como límite
inferior o superior. «Guardar» resta el margen y escribe limites.yaml, igual
que act06_limites.
"""

import argparse
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from lab5_pincher import config
from lab5_pincher._util import run_main, tabla_md
from lab5_pincher.act06_limites import DUROS
from lab5_pincher.config import NOMBRES

PAGINA = """<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8"><title>Actividad 6 · Límites seguros</title>
<style>
 body{font-family:system-ui,sans-serif;margin:24px;max-width:980px;background:#f6f6f6;color:#222}
 h1{font-size:22px;margin:0 0 4px} p.sub{margin:0 0 18px;color:#555}
 .fila{background:#fff;border-radius:10px;padding:14px 16px;margin-bottom:12px;box-shadow:0 1px 3px #0002}
 .top{display:flex;justify-content:space-between;align-items:baseline}
 .nom{font-weight:700;font-size:17px} .val{font-variant-numeric:tabular-nums;color:#444}
 input[type=range]{width:100%;margin:10px 0;height:28px}
 .btns{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
 button{border:0;border-radius:7px;padding:8px 14px;font-size:14px;cursor:pointer;background:#e3e3e3}
 button.inf{background:#d7e6ff} button.sup{background:#ffe0d2} button.paso{background:#eee;min-width:44px}
 .lim{margin-left:auto;font-variant-numeric:tabular-nums}
 .pie{display:flex;gap:10px;align-items:center;margin-top:18px}
 button.guardar{background:#1f7a3a;color:#fff;font-weight:700} button.segura{background:#555;color:#fff}
 pre{background:#fff;padding:12px;border-radius:8px;white-space:pre-wrap}
</style></head><body>
<h1>Actividad 6 · Límites seguros</h1>
<p class="sub">Acércate despacio al tope sin tocarlo. Si un motor suena forzado, retrocede.</p>
<div id="filas"></div>
<div class="pie">
 <button class="segura" onclick="post('/segura',{})">Ir a pose segura</button>
 Margen <input id="margen" type="number" value="5" step="0.5" style="width:60px"> °
 <button class="guardar" onclick="guardar()">Guardar límites</button>
</div>
<pre id="salida"></pre>
<script>
let E=null, tiempos={};
async function post(url,obj){const r=await fetch(url,{method:'POST',body:JSON.stringify(obj)});return r.json();}
function fila(i){
 const d=E.duros[i];
 return `<div class="fila"><div class="top"><span class="nom">${E.nombres[i]}</span>
  <span class="val">objetivo <b id="o${i}">${E.objetivo[i].toFixed(1)}°</b> · medido <b id="m${i}">–</b></span></div>
  <input type="range" id="s${i}" min="${d[0]}" max="${d[1]}" step="1" value="${E.objetivo[i]}"
   oninput="mover(${i},this.value)">
  <div class="btns">
   <button class="paso" onclick="paso(${i},-1)">−1°</button><button class="paso" onclick="paso(${i},1)">+1°</button>
   <button class="inf" onclick="marcar(${i},'inf')">Marcar inferior</button>
   <button class="sup" onclick="marcar(${i},'sup')">Marcar superior</button>
   <span class="lim">inf <b id="li${i}">${E.encontrados[i][0].toFixed(1)}°</b> · sup <b id="ls${i}">${E.encontrados[i][1].toFixed(1)}°</b></span>
  </div></div>`;}
function mover(i,v){document.getElementById('o'+i).textContent=(+v).toFixed(1)+'°';
 clearTimeout(tiempos[i]); tiempos[i]=setTimeout(()=>post('/mover',{i:i,valor:+v}),120);}
function paso(i,d){const s=document.getElementById('s'+i); s.value=(+s.value)+d; mover(i,s.value);}
async function marcar(i,lado){const r=await post('/marcar',{i:i,lado:lado});
 document.getElementById('li'+i).textContent=r.encontrados[i][0].toFixed(1)+'°';
 document.getElementById('ls'+i).textContent=r.encontrados[i][1].toFixed(1)+'°';}
async function guardar(){const r=await post('/guardar',{margen:+document.getElementById('margen').value});
 document.getElementById('salida').textContent=r.mensaje;}
async function refrescar(){const r=await (await fetch('/estado')).json();
 r.medido.forEach((v,i)=>{document.getElementById('m'+i).textContent=v.toFixed(1)+'°';});}
(async()=>{E=await (await fetch('/estado')).json();
 document.getElementById('filas').innerHTML=E.nombres.map((_,i)=>fila(i)).join('');
 setInterval(refrescar,300);})();
</script></body></html>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--puerto', type=int, default=8091)
    args = ap.parse_args()

    def body(io):
        io.move_to(io.safe_pose)
        estado = {
            'objetivo': io.safe_pose.astype(float).copy(),
            'encontrados': np.column_stack([io.lower, io.upper]).astype(float),
            'pendiente': None,
        }
        hay_orden = threading.Event()

        def trabajador():
            # Ejecuta siempre la última orden recibida, con trayectoria interpolada.
            while True:
                hay_orden.wait()
                hay_orden.clear()
                q = estado['pendiente']
                if q is not None:
                    try:
                        io.move_to(q, max(0.4, float(np.max(np.abs(q - io.last_command()))) / 30.0))
                    except Exception as exc:  # noqa: BLE001 - que el hilo siga vivo
                        print(f'Movimiento rechazado: {exc}')

        threading.Thread(target=trabajador, daemon=True).start()

        def ordenar(q):
            estado['objetivo'] = np.clip(q, DUROS[:, 0], DUROS[:, 1])
            estado['pendiente'] = estado['objetivo'].copy()
            hay_orden.set()

        def guardar(margen):
            seguros = estado['encontrados'] + np.array([margen, -margen])
            malos = [NOMBRES[i] for i in range(5) if seguros[i, 0] >= seguros[i, 1]]
            if malos:
                return f'Rango inválido después del margen en {malos}: revisa inferior/superior o reduce el margen.'
            filas = [[NOMBRES[i], f'{seguros[i, 0]:.1f}°', f'{seguros[i, 1]:.1f}°', f'{margen:.1f}°']
                     for i in range(5)]
            tabla = tabla_md(['Articulación', 'Límite inferior', 'Límite superior',
                              'Margen de seguridad'], filas)
            lim = config.load('limites.yaml')
            lim['limite_inferior_deg'] = [round(float(v), 1) for v in seguros[:, 0]]
            lim['limite_superior_deg'] = [round(float(v), 1) for v in seguros[:, 1]]
            lim['margen_deg'] = [float(margen)] * 5
            path = config.save('limites.yaml', lim, 'Límites seguros medidos en la Actividad 6 [grados]')
            out = config.results_dir('act06')
            (out / 'tabla_limites.md').write_text(tabla + '\n', encoding='utf-8')
            print('\n' + tabla)
            return f'{tabla}\n\nGuardado en {path}\nTabla en {out / "tabla_limites.md"}'

        class Manejador(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def responder(self, obj, tipo='application/json'):
                datos = obj.encode() if isinstance(obj, str) else json.dumps(obj).encode()
                self.send_response(200)
                self.send_header('Content-Type', tipo + '; charset=utf-8')
                self.end_headers()
                self.wfile.write(datos)

            def do_GET(self):
                if self.path == '/':
                    return self.responder(PAGINA, 'text/html')
                if self.path == '/estado':
                    return self.responder({
                        'nombres': NOMBRES, 'duros': DUROS.tolist(),
                        'objetivo': estado['objetivo'].tolist(),
                        'medido': io.measured().tolist(),
                        'encontrados': estado['encontrados'].tolist()})
                self.send_error(404)

            def do_POST(self):
                n = int(self.headers.get('Content-Length', 0))
                d = json.loads(self.rfile.read(n) or b'{}')
                if self.path == '/mover':
                    q = estado['objetivo'].copy()
                    q[int(d['i'])] = float(d['valor'])
                    ordenar(q)
                    return self.responder({'ok': True})
                if self.path == '/segura':
                    ordenar(io.safe_pose.astype(float))
                    return self.responder({'ok': True})
                if self.path == '/marcar':
                    i = int(d['i'])
                    estado['encontrados'][i, 0 if d['lado'] == 'inf' else 1] = estado['objetivo'][i]
                    return self.responder({'encontrados': estado['encontrados'].tolist()})
                if self.path == '/guardar':
                    return self.responder({'mensaje': guardar(float(d.get('margen', 5.0)))})
                self.send_error(404)

        servidor = ThreadingHTTPServer(('127.0.0.1', args.puerto), Manejador)
        print(f'Abre http://localhost:{args.puerto} en el navegador. Ctrl+C para salir.')
        try:
            servidor.serve_forever()
        finally:
            servidor.server_close()
            io.move_to(io.safe_pose)

    # Durante la exploración se usan los límites del modelo, no los provisionales.
    run_main(body, 'lab5_act06_web', enforce_limits=False)


if __name__ == '__main__':
    main()
