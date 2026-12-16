"""Actividad 13 con interfaz web: enseñanza y repetición de poses.

Abre http://localhost:8092 en el navegador. Los sliders mueven cada
articulación con debounce. Se guardan poses en poses.yaml (usando la clase
Ensenanza) y se reproduce la secuencia en orden.
"""

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from lab5_pincher._util import run_main
from lab5_pincher.act13_ensenanza import Ensenanza
from lab5_pincher.config import NOMBRES

PAGINA = """<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8"><title>Actividad 13 · Enseñanza y repetición</title>
<style>
 body{font-family:system-ui,sans-serif;margin:24px;max-width:980px;background:#f6f6f6;color:#222}
 h1{font-size:22px;margin:0 0 4px} p.sub{margin:0 0 18px;color:#555}
 .fila{background:#fff;border-radius:10px;padding:14px 16px;margin-bottom:12px;box-shadow:0 1px 3px #0002}
 .top{display:flex;justify-content:space-between;align-items:baseline}
 .nom{font-weight:700;font-size:17px} .val{font-variant-numeric:tabular-nums;color:#444}
 input[type=range]{width:100%;margin:10px 0;height:28px}
 .btns{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-top:8px}
 button{border:0;border-radius:7px;padding:8px 14px;font-size:14px;cursor:pointer;background:#e3e3e3}
 button.paso{background:#eee;min-width:44px}
 button.guardar{background:#1f7a3a;color:#fff;font-weight:700}
 button.segura{background:#555;color:#fff}
 button.rojo{background:#c62828;color:#fff;font-weight:700;padding:12px 22px;font-size:16px}
 button.ir{background:#d7e6ff}
 button.borrar{background:#ffe0d2}
 button.repro{background:#1f7a3a;color:#fff;font-weight:700}
 input[type=text],input[type=number]{border:1px solid #ccc;border-radius:6px;padding:6px 10px;font-size:14px}
 .lim{color:#888;font-size:13px;margin-left:auto}
 .pose{display:flex;gap:10px;align-items:center;padding:6px 0;border-bottom:1px solid #eee;font-size:14px}
 .pose .num{min-width:26px;color:#888;font-variant-numeric:tabular-nums}
 .pose .pnom{font-weight:600;min-width:120px}
 .pose .pq{flex:1;color:#555;font-variant-numeric:tabular-nums;font-size:13px}
 .estado{padding:6px 12px;border-radius:6px;display:inline-block;font-weight:600}
 .estado.play{background:#d4edda;color:#155724}
 .estado.stop{background:#f8d7da;color:#721c24}
 #poseActual{color:#555;margin-left:10px}
 pre{background:#fff;padding:12px;border-radius:8px;white-space:pre-wrap}
</style></head><body>
<h1>Actividad 13 · Enseñanza y repetición</h1>
<p class="sub">Mueve el robot con los sliders y guarda poses. Luego reprodúcelas en orden.</p>
<div class="fila"><b>Poses sugeridas</b> (desde la anterior, mueve solo lo indicado)
<ol style="margin:6px 0 0;columns:2">
 <li>Vertical: base 0, hombro 0, codo 0</li><li>Base 45</li><li>Base 45, hombro 30</li><li>Codo 40</li>
 <li>Muñeca 40</li><li>Pinza 60</li><li>Base −45</li><li>Base −45, hombro −30</li>
</ol></div>
<div id="filas"></div>
<div class="fila">
 <div class="top"><span class="nom">Poses</span>
  <span class="val" id="contador">0 poses (la guía pide al menos 8)</span></div>
 <div class="btns">
  <input type="text" id="nom" placeholder="nombre (opcional)">
  <button class="guardar" onclick="guardarPose()">Guardar pose</button>
 </div>
 <div id="poses" style="margin-top:10px"></div>
</div>
<div class="fila">
 <div class="top"><span class="nom">Reproducción</span></div>
 <div class="btns">
  Tiempo de transición [s]
  <input type="number" id="tiempo" step="0.1" min="0.3" style="width:80px">
  <button onclick="aplicarTiempo()">Aplicar</button>
 </div>
 <div class="btns">
  Veces
  <input type="number" id="veces" value="1" min="1" step="1" style="width:64px">
  <button class="repro" onclick="reproducir()">Reproducir</button>
  <button class="rojo" onclick="detener()">Detener</button>
 </div>
 <div style="margin-top:12px">
  <span class="estado stop" id="estado">Detenido</span>
  <span id="poseActual"></span>
 </div>
 <div class="btns">
  <button class="segura" onclick="irSegura()">Ir a pose segura</button>
 </div>
</div>
<pre id="salida"></pre>
<script>
let E=null, tiempos={}, ocupado={}, posesJson='';
function esc(s){return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;');}
async function post(url,obj){const r=await fetch(url,{method:'POST',body:JSON.stringify(obj)});return r.json();}
function fila(i){
 const lo=E.lower[i], hi=E.upper[i];
 return `<div class="fila"><div class="top"><span class="nom">${E.nombres[i]}</span>
  <span class="val">objetivo <b id="o${i}">${E.objetivo[i].toFixed(1)}°</b> · medido <b id="m${i}">–</b></span></div>
  <input type="range" id="s${i}" min="${lo}" max="${hi}" step="1" value="${E.objetivo[i]}"
   oninput="mover(${i},this.value)">
  <div class="btns">
   <button class="paso" onclick="paso(${i},-1)">−1°</button>
   <button class="paso" onclick="paso(${i},1)">+1°</button>
   <span class="lim">rango [${lo.toFixed(1)}, ${hi.toFixed(1)}]°</span>
  </div></div>`;
}
function mover(i,v){
 document.getElementById('o'+i).textContent=(+v).toFixed(1)+'°';
 if(E.reproduciendo){return;}
 ocupado[i]=true;
 clearTimeout(tiempos[i]);
 tiempos[i]=setTimeout(async()=>{
  try{ await post('/mover',{i:i,valor:+v}); } finally { ocupado[i]=false; }
 },120);
}
function paso(i,d){const s=document.getElementById('s'+i); s.value=(+s.value)+d; mover(i,s.value);}
function pintarPoses(){
 const cont=document.getElementById('poses');
 const P=E.poses;
 if(P.length===0){cont.innerHTML='<div style="color:#888">Sin poses todavía.</div>';}
 else {
  cont.innerHTML=P.map((p,k)=>`
   <div class="pose">
    <span class="num">${k+1}.</span>
    <span class="pnom">${esc(p.nombre)}</span>
    <span class="pq">${p.q_deg.map(v=>v.toFixed(1)).join('°, ')}°</span>
    <button class="ir" data-nombre="${esc(p.nombre)}" onclick="irPose(this.dataset.nombre)">Ir</button>
    <button class="borrar" data-nombre="${esc(p.nombre)}" onclick="borrarPose(this.dataset.nombre)">Borrar</button>
   </div>`).join('');
 }
 document.getElementById('contador').textContent=`${P.length} poses (la guía pide al menos 8)`;
}
async function guardarPose(){
 const nombre=document.getElementById('nom').value.trim();
 const r=await post('/guardar',{nombre:nombre});
 document.getElementById('salida').textContent=r.mensaje||'';
}
async function borrarPose(nombre){
 const r=await post('/borrar',{nombre:nombre});
 document.getElementById('salida').textContent=r.mensaje||'';
}
async function irPose(nombre){
 const r=await post('/ir',{nombre:nombre});
 document.getElementById('salida').textContent=r.mensaje||'';
}
async function aplicarTiempo(){
 const t=+document.getElementById('tiempo').value;
 const r=await post('/tiempo',{valor:t});
 document.getElementById('salida').textContent=r.mensaje||'';
}
async function reproducir(){
 const v=parseInt(document.getElementById('veces').value)||1;
 const r=await post('/reproducir',{veces:v});
 document.getElementById('salida').textContent=r.mensaje||'';
}
async function detener(){
 const r=await post('/detener',{});
 document.getElementById('salida').textContent=r.mensaje||'';
}
async function irSegura(){
 const r=await post('/segura',{});
 document.getElementById('salida').textContent=r.mensaje||'';
}
async function refrescar(){
 const r=await (await fetch('/estado')).json();
 r.medido.forEach((v,i)=>{document.getElementById('m'+i).textContent=v.toFixed(1)+'°';});
 if(r.reproduciendo){
  r.medido.forEach((v,i)=>{
   const s=document.getElementById('s'+i);
   s.value=v; s.disabled=true;
   document.getElementById('o'+i).textContent=v.toFixed(1)+'°';
  });
 } else {
  r.objetivo.forEach((v,i)=>{
   const s=document.getElementById('s'+i);
   if(s.disabled){s.disabled=false;}
   if(ocupado[i]) return;
   if(Math.abs(parseFloat(s.value)-v)>1.5){
    s.value=v;
    document.getElementById('o'+i).textContent=v.toFixed(1)+'°';
   }
  });
 }
 const pj=JSON.stringify(r.poses);
 if(pj!==posesJson){posesJson=pj; E.poses=r.poses; pintarPoses();}
 E.tiempo=r.tiempo;
 const ti=document.getElementById('tiempo');
 if(document.activeElement!==ti && Math.abs(parseFloat(ti.value)-r.tiempo)>0.05){ ti.value=r.tiempo.toFixed(1); }
 const est=document.getElementById('estado');
 if(r.reproduciendo){est.textContent='Reproduciendo…'; est.className='estado play';}
 else{est.textContent='Detenido'; est.className='estado stop';}
 document.getElementById('poseActual').textContent=r.pose_actual?('Pose actual: '+r.pose_actual):'';
 E.reproduciendo=r.reproduciendo;
}
(async()=>{
 E=await (await fetch('/estado')).json();
 document.getElementById('filas').innerHTML=E.nombres.map((_,i)=>fila(i)).join('');
 document.getElementById('tiempo').value=E.tiempo.toFixed(1);
 posesJson=JSON.stringify(E.poses);
 pintarPoses();
 setInterval(refrescar,300);
})();
</script></body></html>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--puerto', type=int, default=8092)
    args = ap.parse_args()

    def body(io):
        io.move_to(io.safe_pose)
        ens = Ensenanza(io)

        estado = {
            'objetivo': io.last_command().astype(float).copy(),
            'tarea': None,
        }
        hay_orden = threading.Event()
        parar_worker = threading.Event()
        orden_lock = threading.Lock()
        repro_inicio = [None]

        def trabajador():
            # Ejecuta siempre la última orden recibida; T = max(0.6, salto_max/25).
            while not parar_worker.is_set():
                hay_orden.wait()
                hay_orden.clear()
                if parar_worker.is_set():
                    return
                tarea = estado['tarea']
                estado['tarea'] = None
                if tarea is None:
                    continue
                with orden_lock:
                    if parar_worker.is_set() or ens.reproduciendo():
                        continue
                    try:
                        io.move_to(tarea['q'], tarea['T'], stop=parar_worker)
                    except Exception as exc:  # noqa: BLE001 - que el hilo siga vivo
                        print(f'Movimiento rechazado: {exc}')

        threading.Thread(target=trabajador, daemon=True).start()

        def pose_actual():
            if not ens.reproduciendo() or repro_inicio[0] is None:
                return None
            if not ens.poses or ens.tiempo <= 0:
                return None
            elapsed = time.monotonic() - repro_inicio[0]
            n = len(ens.poses)
            idx = int(elapsed / max(0.1, ens.tiempo)) % n
            p = ens.poses[idx]
            return f'{idx + 1}. {p["nombre"]}'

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
                    if ens.reproduciendo():
                        # Mientras reproduce, el objetivo sigue al último comando: al
                        # detenerse, los sliders parten de donde quedó el robot.
                        estado['objetivo'] = io.last_command().astype(float).copy()
                    return self.responder({
                        'nombres': NOMBRES,
                        'lower': io.lower.tolist(),
                        'upper': io.upper.tolist(),
                        'objetivo': estado['objetivo'].tolist(),
                        'medido': io.measured().tolist(),
                        'poses': ens.poses,
                        'tiempo': ens.tiempo,
                        'reproduciendo': ens.reproduciendo(),
                        'pose_actual': pose_actual(),
                    })
                self.send_error(404)

            def do_POST(self):
                n = int(self.headers.get('Content-Length', 0))
                d = json.loads(self.rfile.read(n) or b'{}')
                if self.path == '/mover':
                    if ens.reproduciendo():
                        return self.responder({'ok': False,
                            'mensaje': 'Reproducción en curso: los sliders no envían órdenes.'})
                    i = int(d['i'])
                    v = float(d['valor'])
                    v = float(np.clip(v, io.lower[i], io.upper[i]))
                    estado['objetivo'][i] = v
                    q = estado['objetivo'].copy()
                    T = max(0.6, float(np.max(np.abs(q - io.last_command()))) / 25.0)
                    estado['tarea'] = {'q': q, 'T': T}
                    hay_orden.set()
                    return self.responder({'ok': True})
                if self.path == '/guardar':
                    nombre = (d.get('nombre') or '').strip()
                    with orden_lock:
                        if ens.reproduciendo():
                            return self.responder({'ok': False,
                                'mensaje': 'Reproducción en curso: detente primero.'})
                        cmd = f'guardar {nombre}' if nombre else 'guardar'
                        ens.comando(cmd)
                        nposes = len(ens.poses)
                        ult = ens.poses[-1] if nposes else None
                        msg = (f'Guardada "{ult["nombre"]}" ({nposes} poses).' if ult
                               else f'Guardada. {nposes} poses.')
                    return self.responder({'ok': True, 'mensaje': msg})
                if self.path == '/borrar':
                    nombre = (d.get('nombre') or '').strip()
                    if not nombre:
                        return self.responder({'ok': False, 'mensaje': 'Falta el nombre.'})
                    with orden_lock:
                        ens.comando(f'borrar {nombre}')
                        msg = f'Eliminada "{nombre}" ({len(ens.poses)} poses).'
                    return self.responder({'ok': True, 'mensaje': msg})
                if self.path == '/ir':
                    nombre = (d.get('nombre') or '').strip()
                    if ens.reproduciendo():
                        return self.responder({'ok': False,
                            'mensaje': 'Reproducción en curso: detente primero.'})
                    pose = next((p for p in ens.poses if p['nombre'] == nombre), None)
                    if pose is None:
                        return self.responder({'ok': False, 'mensaje': f'No existe "{nombre}".'})
                    q = np.array(pose['q_deg'], dtype=float)
                    estado['objetivo'] = q.copy()
                    estado['tarea'] = {'q': q, 'T': ens.tiempo}
                    hay_orden.set()
                    return self.responder({'ok': True,
                        'mensaje': f'Moviendo a "{nombre}" en {ens.tiempo:.1f} s.'})
                if self.path == '/tiempo':
                    valor = float(d['valor'])
                    with orden_lock:
                        ens.comando(f'tiempo {valor}')
                        t = ens.tiempo
                    return self.responder({'ok': True,
                        'mensaje': f'Tiempo de transición = {t} s.'})
                if self.path == '/reproducir':
                    veces = max(1, int(d.get('veces', 1)))
                    with orden_lock:
                        if ens.reproduciendo():
                            return self.responder({'ok': False,
                                'mensaje': 'Ya hay una reproducción en curso.'})
                        estado['tarea'] = None
                        ens.comando(f'reproducir {veces}')
                        repro_inicio[0] = time.monotonic() if ens.reproduciendo() else None
                    if ens.reproduciendo():
                        return self.responder({'ok': True,
                            'mensaje': f'Reproduciendo {veces} vez/veces.'})
                    return self.responder({'ok': False,
                        'mensaje': 'No se inició: revisa que haya al menos 2 poses.'})
                if self.path == '/detener':
                    ens.comando('detener')
                    repro_inicio[0] = None
                    return self.responder({'ok': True, 'mensaje': 'Deteniendo reproducción…'})
                if self.path == '/segura':
                    if ens.reproduciendo():
                        return self.responder({'ok': False,
                            'mensaje': 'Reproducción en curso: detente primero.'})
                    q = io.safe_pose.astype(float).copy()
                    estado['objetivo'] = q
                    estado['tarea'] = {'q': q, 'T': 4.0}
                    hay_orden.set()
                    return self.responder({'ok': True,
                        'mensaje': 'Yendo a pose segura (4 s).'})
                self.send_error(404)

        servidor = ThreadingHTTPServer(('127.0.0.1', args.puerto), Manejador)
        print(f'Abre http://localhost:{args.puerto} en el navegador. Ctrl+C para salir.')
        try:
            servidor.serve_forever()
        finally:
            servidor.server_close()
            # Detener reproducción
            ens.comando('detener')
            repro_inicio[0] = None
            t0 = time.monotonic()
            while ens.reproduciendo() and time.monotonic() - t0 < 5:
                time.sleep(0.05)
            # Detener trabajador de sliders
            parar_worker.set()
            hay_orden.set()
            if orden_lock.acquire(timeout=3):
                orden_lock.release()
            # Ir a la pose segura con T=4 s
            try:
                io.move_to(io.safe_pose, 4.0)
            except Exception as exc:  # noqa: BLE001
                print(f'No se pudo ir a la pose segura: {exc}')

    run_main(body, 'lab5_act13_web')


if __name__ == '__main__':
    main()
