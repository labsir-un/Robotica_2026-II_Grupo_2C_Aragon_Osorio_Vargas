# CAIN · Visión y clasificación de accesorios de PVC con un ABB IRB 140

**Proyecto final · Robótica Industrial 2026-II · LabSIR · Universidad Nacional de Colombia**

Integrantes: **Cristian Agualimpia · Manuel Aragón · Felipe Osorio · Jhon Vargas**

Video para labSIR: https://youtu.be/mTnue4hFMg4

CAIN es la primera estación de una línea de cuatro estaciones que clasifica y ensambla accesorios de PVC de 1/2 pulgada. Una cámara observa la zona de recogida. Un modelo YOLO de segmentación reconoce cada pieza (tee, unión o acople, y codo) y una búsqueda geométrica encuentra un tramo donde caben los dos dedos de la pinza. Después, una homografía convierte ese punto de píxeles a milímetros sobre el plano de trabajo del robot. Una interfaz de escritorio en Python (HMI) envía la orden por OPC UA al controlador IRC5, a través del ABB IoT Gateway. El programa RAPID recoge la pieza con una pinza neumática y la deja en el compartimento de su clase.

| Foto de la cámara | Detección con YOLO | Propuestas de agarre |
|---|---|---|
| ![Ocho piezas sobre la base](Codigo/ejemplos_vision/originales/PVC_20261212_212851_757890_0051.jpg) | ![Clases detectadas](Codigo/ejemplos_vision/predicciones/PVC_20261212_212851_757890_0051.jpg) | ![Espacio estimado para los dedos](Codigo/ejemplos_vision/agarres/PVC_20261212_212851_757890_0051.jpg) |

En esta foto de prueba el modelo detecta 3 codos, 3 tees y 2 acoples, con una confianza de entre 0,89 y 0,96. En verde se ven los dedos propuestos para 6 piezas. Los 2 acoples vistos de frente quedan en rojo porque su eje es ambiguo.

---

## Contenido

1. [Qué pide el proyecto](#1-qué-pide-el-proyecto)
2. [Arquitectura de la estación](#2-arquitectura-de-la-estación)
3. [Organización del repositorio](#3-organización-del-repositorio)
4. [Requisitos e instalación](#4-requisitos-e-instalación)
5. [Prueba rápida sin robot](#5-prueba-rápida-sin-robot)
6. [Visión artificial](#6-visión-artificial)
7. [Selección del agarre](#7-selección-del-agarre)
8. [Calibración: de píxeles a milímetros](#8-calibración-de-píxeles-a-milímetros)
9. [La HMI](#9-la-hmi)
10. [Comunicación OPC UA](#10-comunicación-opc-ua)
11. [Protocolo de órdenes HMI ↔ RAPID](#11-protocolo-de-órdenes-hmi--rapid)
12. [Ciclo de recogida en la HMI](#12-ciclo-de-recogida-en-la-hmi)
13. [Programa RAPID](#13-programa-rapid)
14. [Banda transportadora](#14-banda-transportadora)
15. [Pinza neumática](#15-pinza-neumática)
16. [RobotStudio y controlador físico](#16-robotstudio-y-controlador-físico)
17. [Pruebas automáticas](#17-pruebas-automáticas)
18. [Resultados en la celda real](#18-resultados-en-la-celda-real)
19. [Seguridad y límites conocidos](#19-seguridad-y-límites-conocidos)
20. [Posibles mejoras](#20-posibles-mejoras)
21. [Utilidades y scripts adicionales](#21-utilidades-y-scripts-adicionales)
22. [Solución de problemas](#22-solución-de-problemas)

---

## 1. Qué pide el proyecto

La línea tiene cuatro estaciones, cada una con un robot industrial y un PhantomX Pincher:

| Estación | Robot | Función |
|---|---|---|
| **1 · CAIN** | ABB IRB 140 + Pincher P1 | Visión y clasificación de las piezas |
| 2 | Epson T3 "Junior" + P2 | Orientación de las piezas según la receta |
| 3 | Motoman MH6 "El Chambeador" + P3 | Inserción y ensamble por presión |
| 4 | ABB "Abel" + P4 | Inspección, aceptación o rechazo |

Para la estación 1, la guía pide cuatro cosas:

1. **Reconocer.** Identificar con visión al menos el codo, la unión y la tee.
2. **Ubicar.** Estimar la posición de cada pieza en la zona de trabajo.
3. **Clasificar.** El Pincher P1 separa y preposiciona las piezas; CAIN recoge cada una y la deja en el puesto de su clase.
4. **Entregar.** Actualizar el inventario, marcar el lote como CLASIFICADO y pasarlo a la estación 2.

Toda la línea comparte estos requisitos: visión artificial, una HMI común, transferencia confirmada entre estaciones, exclusión mutua entre el ABB y el Pincher, y seguridad.

---

## 2. Arquitectura de la estación

```mermaid
flowchart LR
    CAM[Cámara<br/>USB o URL de video] --> VIS[Visión<br/>YOLO26s-seg + agarre]
    VIS --> PLANO[Homografía<br/>píxeles → mm]
    PLANO --> HMI[HMI en Python<br/>PySide6]
    HMI <-->|OPC UA cifrado<br/>usuario y contraseña| GW[ABB IoT Gateway<br/>servidor OPC UA]
    GW <-->|red local| IRC5[Controlador IRC5<br/>o RobotStudio]
    IRC5 --> RAPID[RAPID · Module1<br/>main + HMI_Ciclo]
    RAPID --> ROBOT[ABB IRB 140<br/>pinza neumática]
    RAPID --> IO[Señales de E/S<br/>banda y pinza]
```

| Componente | Qué hace |
|---|---|
| **Cámara** | Mira la zona de recogida. Puede ser una webcam USB (índice) o una transmisión HTTP, por ejemplo la de un celular. |
| **Visión** | Segmenta cada pieza con YOLO, la clasifica y busca un tramo con espacio para los dedos. |
| **Homografía** | Convierte cada punto de la imagen a mm sobre el plano `Workobject_5`. |
| **HMI** | Calibra el plano, muestra las detecciones en vivo, mueve la banda y envía las órdenes de recogida. |
| **ABB IoT Gateway** | Publica las variables RAPID y las señales de E/S del IRC5 como nodos OPC UA. |
| **RAPID** | Recibe la orden, valida alcance y estado, mueve el robot y confirma la orden. |
| **Celda** | ABB IRB 140 con controlador IRC5, banda transportadora, canasta de tres compartimentos y pinza neumática de dedos paralelos. |

El recorrido completo tiene seis pasos:

1. **Captura.** Se toma la imagen de una cámara USB o de una URL de video.
2. **Detección.** YOLO segmenta cada pieza y la clasifica como T, acople o codo.
3. **Agarre.** Se busca un tramo de la pieza con espacio libre para los dos dedos.
4. **Plano.** El punto se convierte de píxeles a milímetros en `Workobject_5` con una homografía.
5. **Orden.** La HMI elige la pieza más confiable con agarre válido y la envía por OPC UA.
6. **Movimiento.** RAPID recoge la pieza y la deja en el puesto de su clase.

---

## 3. Organización del repositorio

```
Proyecto_Cain/
├── readme.md                      ← este documento
├── DiseñoGripper/
│   └── CAD/Gripper_Neumatico_Cain.iam     Ensamble de la pinza en Inventor
├── RobotStudio/
│   ├── README.md                  Configuración de RobotStudio y señales
│   └── RAPID/
│       ├── Module1.mod            Secuencia original del laboratorio (puntos fijos)
│       ├── VisionPrueba.mod       Cálculo del objetivo sin mover el robot
│       ├── virtual/Module1.mod    Protocolo HMI para el controlador virtual
│       └── fisico/Module1.mod     Protocolo HMI para el controlador físico
└── Codigo/
    ├── README.md                  Guía detallada de instalación y uso
    ├── requirements.txt           Dependencias de Python
    ├── config/
    │   ├── hmi.json               Perfiles virtual y físico, estabilización
    │   ├── Plano_Final_1.json     Plano medido en la celda real (1920 × 1080)
    │   ├── plano_test1.json       Plano de prueba (200 × 500 mm)
    │   ├── calibracion.json       Configuración de la calibración con ArUco
    │   └── ArUco_A4.pdf           Hoja de marcadores para imprimir al 100 %
    ├── modelos/best.pt            Pesos entrenados de YOLO26s-seg
    ├── entrenamiento/yolo26s_pvc_camara_20/   Métricas, curvas y matrices de confusión
    ├── ejemplos_vision/           Fotos originales, predicciones, agarres y CSV
    └── scripts/
        ├── main/                  Ejecutables: hmi.py, main.py, visor en vivo, marcadores
        ├── hmi/                   Ventana, pestañas, visor, hilos Qt y estilo
        ├── vision/                Plano calibrado y segmentación en la zona de trabajo
        ├── lib/                   Cámara, detección, agarre, homografía, OPC UA, registro
        ├── communication/         Cliente OPC UA del robot y mandos de la banda
        ├── control/               Máquina de estados del ciclo de recogida
        ├── robot/                 Certificados y pruebas manuales contra RobotStudio
        ├── ejemplos/              Procesamiento por lote de las fotos de ejemplo
        └── tests/                 Pruebas automáticas sin robot
```

Guías complementarias: [Codigo/README.md](Codigo/README.md) explica cada mando de la HMI y [RobotStudio/README.md](RobotStudio/README.md) explica las señales y la conexión al gateway.

---

## 4. Requisitos e instalación

### Hardware

- Robot ABB IRB 140 con controlador IRC5 (RobotWare 6.x), o su estación virtual en RobotStudio.
- Banda transportadora gobernada por dos salidas digitales del IRC5: dirección y habilitación.
- Pinza neumática de dedos paralelos con electroválvula en una salida digital.
- Cámara USB o una cámara IP o de celular que transmita por HTTP.
- PC con Windows y Python 3.13. La inferencia corre en CPU, así que no hace falta GPU.

### Software

| Paquete | Versión | Uso |
|---|---|---|
| `ultralytics` | 8.4.236 | Inferencia YOLO de segmentación |
| `torch` / `torchvision` | 2.15.0 / 0.29.2 | Motor de inferencia en CPU |
| `opencv-python` | 5.1.0.95 | Captura, geometría y dibujo |
| `numpy` | 2.5.5 | Álgebra y homografía |
| `scikit-image` | 0.26.0 | Esqueleto de las máscaras para el agarre |
| `PySide6-Essentials` | 6.8.3 | Interfaz gráfica Qt |
| `asyncua` | 2.2.0 | Cliente OPC UA |
| `cryptography` | 51.0.1 | Certificados y cifrado de la sesión OPC UA |

Del lado de ABB hacen falta RobotStudio y el **ABB IoT Gateway**. El sistema del controlador debe tener las opciones **PC Interface** e **IoT Data Gateway**.

### Instalación

En PowerShell, desde la carpeta `Codigo`:

```powershell
cd Codigo
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

Para conectarse al robot hace falta además una identidad OPC UA local:

```powershell
.\.venv\Scripts\python.exe scripts/robot/generar_certificado.py
```

Después, en el gateway, marca como confiable el certificado del cliente y guarda el certificado verificado del servidor como `certs/server_cert.der`. Cada equipo conserva sus propias claves. El repositorio no publica certificados ni credenciales.

---

## 5. Prueba rápida sin robot

La visión y la HMI se pueden probar sin cámara, sin certificados y sin RobotStudio:

```powershell
cd Codigo
.\.venv\Scripts\python.exe scripts/main/hmi.py
```

1. Pulsa **Abrir imagen** y elige una foto de [`ejemplos_vision/originales`](Codigo/ejemplos_vision/originales/).
2. Pulsa **Activar YOLO**.
3. Sin calibración, la HMI muestra las detecciones y los agarres en píxeles. Si cargas un plano (por ejemplo `config/plano_test1.json`), la tabla muestra además X e Y en mm.

Para procesar todas las fotos de ejemplo de una vez:

```powershell
.\.venv\Scripts\python.exe scripts/ejemplos/aplicar.py    # predicciones y detecciones.csv
.\.venv\Scripts\python.exe scripts/ejemplos/agarres.py    # vistas de agarre y candidatos.json
```

---

## 6. Visión artificial

### Modelo

| Parámetro | Valor |
|---|---|
| Arquitectura | YOLO26s de segmentación (Ultralytics) |
| Pesos | [`Codigo/modelos/best.pt`](Codigo/modelos/best.pt) |
| Entrenamiento | 20 épocas, imágenes de 640 px |
| Clases | `0 tee` · `1 coupling` (acople o unión) · `2 elbow` (codo) |
| Ejecución | CPU, solo sobre la zona de trabajo recortada |
| Confianza mínima del visor | 0,25 (ajustable en la HMI) |
| IoU de supresión | 0,65, con máscaras a resolución original |

### Cómo se procesa cada imagen

| Etapa | Qué hace |
|---|---|
| Captura | Toma el fotograma más reciente de la cámara o de la imagen abierta. |
| Detección | YOLO segmenta cada pieza y le asigna su clase. |
| Contorno | De cada máscara se toma el contorno exterior más grande: ese polígono es la pieza. |
| Agarre | Se buscan tramos con caras paralelas y espacio libre para los dedos (sección 7). |
| Transformación | El punto de agarre se proyecta al plano `Workobject_5` en mm y se calcula el ángulo del eje de los dedos. |
| Traducción | La clase de YOLO se convierte en el `Tipo_Pieza` que espera RAPID: 0 T, 1 acople, 2 codo. |

### Métricas

Los datos completos están en [`entrenamiento/yolo26s_pvc_camara_20/metricas.json`](Codigo/entrenamiento/yolo26s_pvc_camara_20/metricas.json), junto con las curvas F1 y PR y las matrices de confusión de cada conjunto.

| Conjunto | Fotos | Instancias | mAP50 máscaras | mAP50-95 máscaras |
|---|---|---|---|---|
| Validación | 36 | 112 | 0,925 | 0,869 |
| Prueba | 25 | 103 | 0,979 | 0,956 |
| Prueba con la cámara de la celda | 11 | 61 | 0,987 | 0,980 |

mAP50 de máscaras por clase:

| Clase | Validación | Prueba | Prueba con cámara |
|---|---|---|---|
| Tee | 0,934 | 0,985 | 0,978 |
| Acople | 0,913 | 0,984 | 0,995 |
| Codo | 0,927 | 0,967 | 0,988 |

Comportamiento del visor con confianza 0,25, contando piezas:

| Conjunto | Etiquetadas | Predichas | Correctas | Omitidas | Falsos positivos |
|---|---|---|---|---|---|
| Validación · cámara | 29 | 34 | 29 | 0 | 5 |
| Validación · histórico | 83 | 92 | 75 | 8 | 17 |
| Prueba · cámara | 61 | 61 | 61 | 0 | 0 |
| Prueba · histórico | 42 | 50 | 42 | 0 | 8 |

Entre clases, el modelo casi no se confunde. Su error más común es detectar una pieza donde solo hay fondo. Las matrices de confusión de cada conjunto están en la carpeta de entrenamiento.

![Matriz de confusión](Codigo/entrenamiento/yolo26s_pvc_camara_20/confusion_matrix.png)

---

## 7. Selección del agarre

El cálculo está en [`scripts/lib/seleccion_agarre.py`](Codigo/scripts/lib/seleccion_agarre.py).

1. Se toma el contorno exterior principal de la máscara, sin huecos.
2. Se calcula el esqueleto de la pieza para encontrar sus tramos rectos.
3. En cada tramo se buscan caras paralelas y se comprueba que haya espacio libre a ambos lados para los dos dedos. Para eso se usa un mapa de ocupación con todas las máscaras detectadas.
4. Se guardan hasta 3 candidatos por pieza, ordenados por preferencia. El primero es el propuesto.
5. Cada candidato tiene centro, ancho y ángulo del eje en píxeles. El ángulo se mide desde +X hacia +Y de la imagen, módulo 180°. El eje es paralelo a los dedos y el cierre es perpendicular.

Estados posibles de una pieza:

| Estado | Significado |
|---|---|
| Propuesta | Tiene al menos un agarre válido. |
| Sin tramo | No se encontró un tramo recto donde apoyar los dedos. |
| Sin espacio o tramo | Hay tramos, pero ninguno deja sitio libre para los dedos. |
| Eje ambiguo | No se puede definir un eje (por ejemplo, un acople visto de frente). |

Una pieza puede estar bien identificada y aun así quedarse sin agarre. Las dimensiones de los dedos que usa el cálculo son aproximadas.

---

## 8. Calibración: de píxeles a milímetros

### Homografía

La cámara mira el plano de recogida con cierta inclinación. Una **homografía** H de 3 × 3 relaciona cada píxel (u, v) con un punto (X, Y) del plano:

```
[X·w, Y·w, w]ᵀ = H · [u, v, 1]ᵀ      →      X = (X·w)/w ,  Y = (Y·w)/w
```

H se calcula con cuatro correspondencias píxel ↔ mm ([`scripts/vision/plano.py`](Codigo/scripts/vision/plano.py)). El resultado siempre se expresa en el marco **`Workobject_5`**, que es el que usa RAPID para recoger.

### Calibración manual (la usada en la celda real)

1. En la pestaña **Calibración**, abre una foto o congela un fotograma de la cámara.
2. Marca **P1–P4**: cuatro esquinas fijas y coplanares de la zona de recogida, siguiendo el perímetro. Para corregir un punto, pulsa su botón y vuelve a hacer clic.
3. Lleva el TCP del robot a cada esquina y lee sus coordenadas en el FlexPendant.
4. Escribe X e Y de cada esquina y elige el marco en que las mediste:
   - **Workobject_5**: las coordenadas se usan tal cual.
   - **Base**: la HMI las convierte a `Workobject_5`. Resta el origen del objeto (−106,74; −622,16) e intercambia X e Y, porque el cuaternión del `oframe` gira el plano. La Z queda a cargo de RAPID.
5. Pulsa **Calcular homografía**. El borde amarillo es el área calibrada y el verde, la zona de trabajo.
6. Si quieres, pulsa **Delimitar zona** para restringir la recogida a cuatro vértices dentro del plano.
7. Guarda el plano en JSON. Al cargarlo, H se recalcula desde las correspondencias.

Plano final medido en la celda ([`config/Plano_Final_1.json`](Codigo/config/Plano_Final_1.json), 1920 × 1080, marco Base):

| Esquina | X (mm) | Y (mm) |
|---|---|---|
| P1 | 351,4 | −604,7 |
| P2 | −208,7 | −618,5 |
| P3 | −201,1 | −809,1 |
| P4 | 338,3 | −789,9 |

La zona mide unos **560 × 190 mm**. El plano de prueba (`plano_test1.json`) usa otra referencia de 200 × 500 mm: los dos planos no son intercambiables.

> Hay que calibrar de nuevo si cambia la posición de la cámara, el zoom o la resolución. La homografía representa solo el plano calibrado: no corrige la altura de las piezas (paralaje) ni la distorsión del lente.

### Calibración con ArUco (alternativa)

`config/ArUco_A4.pdf` trae marcadores de unos 40 mm para imprimir al 100 %. Sus centros se declaran en `config/calibracion.json` y se calibra con:

```powershell
.\.venv\Scripts\python.exe scripts/main/main.py 0 --solo-calibrar
```

En la celda se usó la calibración manual. Las medidas de los marcadores siguen sin confirmar (`medidas_confirmadas: false`).

---

## 9. La HMI

Se ejecuta con `scripts/main/hmi.py`. Está hecha en PySide6 y tiene dos pestañas.

### Barra superior

Fuente de video (índice USB o URL), **Iniciar o Detener cámara**, **Abrir imagen** y **Activar o Desactivar YOLO**. También muestra los FPS, la latencia de YOLO y el tiempo total por cuadro.

### Pestaña Calibración

Congela la imagen, permite marcar P1–P4 con sus mm, elegir el marco de las medidas, calcular la homografía, delimitar la zona y guardar o cargar el plano. Al mover el cursor muestra X e Y en `Workobject_5`.

### Pestaña Ejecución

- **Visor:** muestra las detecciones sobre la zona de trabajo y los ejes +X / +Y.
- **Tabla de piezas:** ID, clase, confianza, X e Y en mm y estado del agarre.
- **Panel de estado:** OPC UA, variables RAPID, ocupación del robot, cámara, banda, pinza, señales y ciclo.
- **Perfil y conexión:** selector de perfil y botón **Conectar OPC UA**.
- **Banda manual:** sentido, duración, **Deslizar banda** y **Parar banda**.
- **Recogida:** **Recoger una pieza** y **Recoger todas**, con **Pausa** y **Detener**.
- **Recuperación:** **Ir a Home** y **Restablecer ciclo**.
- **Registro:** eventos con su hora.

### Perfiles

| Perfil | Qué permite |
|---|---|
| **Virtual · CAIN** | Todo: banda manual, recogida individual y por lote contra el controlador virtual. |
| **Físico · solo lectura** | Leer variables y señales del robot real sin mandar movimientos. |
| **Físico · operación** | Banda manual y recogida de una pieza a la vez. Pide confirmación en cada sesión. Los mandos críticos se activan manteniendo el botón 1 s y soltando. |

### Funcionamiento interno

- **Hilos separados.** Cámara, visión y comunicación OPC UA corren en hilos de trabajo independientes. La visión siempre procesa el fotograma más reciente y descarta los viejos, así la interfaz no se congela.
- **Lectura continua.** La HMI lee el estado del robot varias veces por segundo y lo refleja en el panel.
- **Orden segura.** Antes de enviar una orden exige robot libre, banda detenida, plano calibrado, YOLO reciente y una pieza con agarre válido.

### Configuración

[`config/hmi.json`](Codigo/config/hmi.json):

| Clave | Significado |
|---|---|
| `virtual.controlador` | Nombre del controlador virtual (`CAIN_Virtual`) |
| `fisico.controlador` | Alias del controlador físico (en el repositorio, `IRC5_CAIN_EJEMPLO`) |
| `fisico.ip_controlador`, `fisico.system_name` | Identificación del equipo real |
| `namespace` | Espacio de nombres OPC UA de las variables (3) |
| `modulo` | Módulo RAPID donde están las variables (`Module1`) |
| `estabilizacion_s` | Espera antes de medir una pieza (1,0 s) |

---

## 10. Comunicación OPC UA

```
HMI (Python, asyncua)  ⇄  ABB IoT Gateway (servidor OPC UA)  ⇄  IRC5 / RobotStudio
```

- **URL del gateway:** `opc.tcp://localhost:61510/ABB.IoTGateway`. Está definida en [`scripts/lib/comunicacion_opcua.py`](Codigo/scripts/lib/comunicacion_opcua.py) y se cambia si el gateway corre en otro equipo.
- **Seguridad:** política Basic256Sha256 con firma y cifrado, más usuario y contraseña del gateway. Las credenciales se piden al conectar y no se guardan en el repositorio.
- **Descubrimiento:** en cada conexión el cliente busca por nombre las variables RAPID del módulo y las señales bajo `IO_System/IO_Signals`. Comprueba que exista exactamente un nodo por nombre, que tenga el tipo esperado y que sea accesible. Los NodeId encontrados quedan en el registro.
- **Escritura verificada:** cada escritura importante se relee para confirmar que llegó.
- **Sin envíos automáticos:** al conectar o reconectar no se manda ninguna orden.

### Variables compartidas

| Variable | Tipo | Quién escribe | Significado |
|---|---|---|---|
| `Pos_X`, `Pos_Y` | num | HMI | Posición del agarre en mm sobre `Workobject_5` |
| `Tipo_Pieza` | num | HMI | 0 T · 1 acople · 2 codo · 3 orden de ir a Home |
| `HMI_Id` | num | HMI | Número de la orden; se escribe al final, después de verificar los datos |
| `HMI_Listo` | bool | RAPID | El robot espera una orden |
| `Ocupado` | bool | RAPID | El robot está ejecutando una orden |
| `HMI_Fin` | num | RAPID | Número de la última orden terminada |
| `HMI_HomeOK` | bool | RAPID | Se puede volver a Home con seguridad |
| `HMI_Rechazo` | bool | RAPID | La última orden se descartó sin movimiento |
| `HMI_Recuperable` | bool | RAPID | Hay una orden interrumpida que se puede descartar |
| `HMI_Rearmar` | bool | HMI | Confirma la recuperación de una orden interrumpida |
| `Angulo` | num | — | Reservada; la HMI no la modifica y RAPID todavía no gira la pinza |

---

## 11. Protocolo de órdenes HMI ↔ RAPID

La regla es simple: **si `HMI_Id = HMI_Fin`, no hay nada pendiente.** Cuando la HMI escribe un número nuevo en `HMI_Id`, hay trabajo. Al terminar, RAPID copia ese número en `HMI_Fin`.

```mermaid
sequenceDiagram
    participant H as HMI (Python)
    participant V as Variables compartidas
    participant R as RAPID (main)
    R->>V: HMI_Listo = TRUE
    Note over R: Espera HMI_Id ≠ HMI_Fin
    H->>V: Pos_X, Pos_Y, Tipo_Pieza
    H->>V: relee y verifica
    H->>V: HMI_Id = n (al final)
    R->>V: HMI_Listo = FALSE · Ocupado = TRUE
    Note over R: Valida banda y alcance,<br/>recoge y deja la pieza
    R->>V: HMI_Fin = n · Ocupado = FALSE
    H->>H: HMI_Fin = n → cuenta la pieza
```

1. **Estoy libre.** RAPID pone `HMI_Listo = TRUE` y espera.
2. **Dónde y qué.** La HMI escribe `Pos_X`, `Pos_Y` y `Tipo_Pieza`, y los relee.
3. **¡Ve!** La HMI escribe un `HMI_Id` nuevo.
4. **Trabajando.** RAPID pone `Ocupado = TRUE`, recoge la pieza y la deja en su canasta.
5. **Terminé.** RAPID devuelve el mismo número en `HMI_Fin` y pone `Ocupado = FALSE`. La HMI cuenta la pieza y sigue con la próxima.

Un solo cliente debe escribir en estas variables. `HMI_Fin = n` con `Ocupado = FALSE` indica que la secuencia terminó, pero no certifica que la pieza física quedara bien recogida.

---

## 12. Ciclo de recogida en la HMI

La máquina de estados está en [`scripts/control/ciclo.py`](Codigo/scripts/control/ciclo.py).

```mermaid
stateDiagram-v2
    [*] --> Espera
    Espera --> Estabilizacion: Recoger una pieza / Recoger todas
    Estabilizacion --> Localizacion: 1 s con imagen quieta
    Localizacion --> Validacion: piezas de la visión
    Validacion --> Envio: mayor confianza con agarre válido
    Envio --> RAPID_ocupado: HMI_Id escrito
    RAPID_ocupado --> Espera: HMI_Fin = HMI_Id
    RAPID_ocupado --> Estabilizacion: siguiente pieza del lote
    RAPID_ocupado --> Detenido: HMI_Rechazo o 90 s sin respuesta
    Detenido --> Espera: Restablecer ciclo
```

| Estado | Qué pasa |
|---|---|
| **Espera** | Solo escucha; no hay orden en curso. |
| **Estabilización** | Deja pasar 1 s (`estabilizacion_s`) para tener una imagen quieta y exige un fotograma nuevo. |
| **Localización** | Toma las piezas que entrega la visión, con su posición y tipo. |
| **Validación** | Elige la de mayor confianza con agarre válido. En lote, no repite una pieza de la misma clase a menos de 15 mm de otra ya recogida. |
| **Envío** | Escribe la orden en las variables compartidas, con `HMI_Id` al final. |
| **RAPID ocupado** | El robot ejecuta; la HMI vigila `Ocupado` y `HMI_Fin`. |
| **Termina** | `HMI_Fin` igual al número enviado: cuenta la pieza y vuelve a Espera, o pasa a la siguiente del lote. |
| **Rechazada** | RAPID marcó `HMI_Rechazo`: la HMI se detiene con "Orden descartada". |
| **Sin respuesta** | 90 s sin confirmación: error y sin reintento automático. |

**Pausa** y **Detener** afectan solo a los envíos siguientes. No cancelan una trayectoria ya aceptada ni sustituyen las paradas de seguridad del robot.

---

## 13. Programa RAPID

### Módulos

| Archivo | Uso |
|---|---|
| [`RAPID/Module1.mod`](RobotStudio/RAPID/Module1.mod) | Secuencia original del laboratorio: mientras `DI_01 = 1` recoge en puntos fijos una T, un codo y un acople. Pinza en `DO_05`. |
| [`RAPID/virtual/Module1.mod`](RobotStudio/RAPID/virtual/Module1.mod) | Protocolo HMI para la estación virtual. Señales `FWD_Conveyor`, `BWD_Conveyor` y `DO_01`; velocidad `v100`. Incluye `DescartarOrdenVirtual`. |
| [`RAPID/fisico/Module1.mod`](RobotStudio/RAPID/fisico/Module1.mod) | Protocolo HMI para el IRC5 real. Señales `DIR_Conveyor`, `ENA_Conveyor` y `DO_05`; velocidad `Vel_Cain` (70 mm/s); `Workobject_5` a Z = −117 mm. |
| [`RAPID/VisionPrueba.mod`](RobotStudio/RAPID/VisionPrueba.mod) | Recibe datos de visión, calcula el objetivo y la aproximación y responde, sin mover el robot. |

Los tres `Module1` definen el mismo módulo: en `T_ROB1` se carga uno solo.

### Datos que declara Module1 (versión HMI)

| Dato | Tipo | Para qué sirve |
|---|---|---|
| `Workobject_5` | PERS wobjdata | Plano de recogida de la cámara. El `oframe` intercambia X e Y y apunta Z hacia abajo. Origen en Z −50 mm (virtual) y −117 mm (físico). |
| `Workobject_2` | PERS wobjdata | Zona de entrega, con el puesto de cada clase. |
| `Target_Home` | CONST | Reposo: 524 mm al frente de la base y 350 mm de altura. |
| `Target_int`, `Target_int_b` | CONST | Puntos de paso antes de bajar a recoger y antes de ir a entregar. |
| `Target_T`, `_Codo`, `_Acople` | CONST | Referencia de recogida de cada clase: aporta orientación y configuración; su X e Y se reemplazan. |
| `Target_T_b`, `_Codo_b`, `_Acople_b` | CONST | Puesto de entrega de cada clase en `Workobject_2`, separados 180 mm. |
| `Gripper_Cain_1` | PERS tooldata | Pinza: TCP a 79,3 mm en X y 182,3 mm en Z de la brida, girado 30°, 1 kg. |
| `Altura_T`, `_Codo`, `_Acople` | CONST | Altura de agarre: 14,50, 13,92 y 12,88 mm. |
| `Altura_Aprox` | CONST | 80 mm de aproximación sobre la pieza. |
| `Tiempo_Gripper` | CONST | 3 s de espera al abrir o cerrar la pinza. |
| `HMI_Target` | VAR robtarget | Único objetivo dinámico: copia de la referencia de la clase con X e Y de la visión. |

### `main`

1. Al arrancar limpia `HMI_HomeOK`, `HMI_Listo`, `HMI_Recuperable` y `HMI_Rearmar`.
2. **Recuperación.** Si quedó una orden abierta (`Ocupado` u `HMI_Id ≠ HMI_Fin`), espera a que el robot esté quieto. Luego comprueba que esté en un punto conocido (`Target_int`, `Target_int_b` o `Target_Home`), con la banda y la pinza apagadas. Si es así, marca `HMI_Recuperable` y espera a que la HMI confirme con `HMI_Rearmar`. Entonces descarta la orden (`HMI_Rechazo = TRUE`, `HMI_Fin = HMI_Id`). Si la postura o la orden cambiaron, se detiene y pide revisión local.
3. Si el robot está en un origen conocido, guarda su postura y habilita `HMI_HomeOK`.
4. **Bucle.** Pone `HMI_Listo = TRUE` y espera `HMI_Id ≠ HMI_Fin`. Al llegar la orden comprueba que la banda esté deshabilitada y el robot libre, marca `Ocupado` y:
   - con `Tipo_Pieza = 3`, vuelve a `Target_Home` a `v50`, solo si `HMI_HomeOK` lo permite y la pinza está abierta;
   - con 0, 1 o 2, ejecuta `HMI_Ciclo`.
5. Copia el número en `HMI_Fin` y libera `Ocupado`.

### `HMI_Ciclo` y las trayectorias

1. Lee `Tipo_Pieza` y toma la referencia y la altura de esa clase. Con un tipo no válido se detiene.
2. Reemplaza X e Y de la referencia por `Pos_X` y `Pos_Y`, y conserva la orientación.
3. **`HayAlcance`** calcula los ejes de la aproximación y del agarre con `CalcJointT`. Si alguno no es alcanzable, marca `HMI_Rechazo` y no mueve el robot.
4. Abre la pinza, espera 1 s y va a `Target_Home`.
5. Llama a `Path_Move_T`, `Path_Move_Codo` o `Path_Move_Acople`:

```
RESET pinza → Target_int → 80 mm sobre la pieza → baja con parada fine
→ SET pinza + 3 s → sube → Target_int → Target_int_b → puesto de su clase
→ RESET pinza + 3 s → Target_int_b
```

Las alturas van con signo negativo en `Offs`, por ejemplo `Offs(HMI_Target,0,0,-Altura_T)`, porque el eje Z de `Workobject_5` apunta hacia abajo. Todos los movimientos son `MoveJ`.

### Funciones de seguridad en RAPID

| Función | Qué comprueba |
|---|---|
| `CoincidePostura` | Que los seis ejes estén a menos de 0,1° de una postura de referencia. |
| `EnPunto` | Que el robot esté en un robtarget dado. |
| `OrigenConocido` | Banda y pinza apagadas, y robot en `Target_int`, `Target_int_b` o `Target_Home`. |
| `PuedeVolverHome` | `HMI_HomeOK` activo, pinza abierta y robot en la postura del fin de la última recogida. |
| `HayAlcance` | Que la aproximación y el agarre tengan solución de ejes. |

### `VisionPrueba`

Sirve para validar la comunicación y el cálculo del objetivo sin mover el robot:

| Parte | Qué hace |
|---|---|
| `V_Pos_X`, `V_Pos_Y`, `V_Angulo`, `V_Tipo_Pieza` | Datos de visión, con prefijo para no chocar con Module1. |
| `Nueva_Orden`, `Id_Orden`, `Id_Respuesta` | Intercambio con el PC. |
| `Terminado`, `Aceptado` | Fin del cálculo y validez del objetivo. |
| `Crear_Target` | Aplica X, Y y el giro de visión (`OrientZYX`) sobre la referencia de la clase y la sube a su altura. |
| `Calcular_Objetivo` | Deja `Objetivo_Prueba` y `Aproximacion_Prueba`, 80 mm más arriba. |
| `Probar_Vision` | Rutina de inicio: espera la orden, calcula, responde y marca `Terminado`. |

A diferencia de Module1, este módulo sí usa el ángulo de la visión, aunque solo para calcular el punto.

---

## 14. Banda transportadora

La banda se gobierna con dos salidas digitales: **dirección** y **habilitación**.

| Mando | Dirección | Habilitación |
|---|---|---|
| Avanzar | 1 | 1 |
| Retroceder | 0 | 1 |
| Parar | sin cambio | 0 |

Secuencia de cada desplazamiento ([`scripts/communication/conveyor.py`](Codigo/scripts/communication/conveyor.py)):

1. Deshabilita y comprueba la lectura.
2. Fija la dirección y la relee.
3. Habilita y la relee.
4. Cuenta el tiempo elegido (0,10 a 30 s) y deshabilita.

El tiempo se mide en el PC a partir de la lectura de habilitación, así que puede variar con la latencia de OPC UA. El motor no tiene realimentación: una salida leída no confirma que la banda se movió o se detuvo. RAPID se niega a recoger mientras la habilitación esté activa.

---

## 15. Pinza neumática

- Pinza de dedos paralelos diseñada para los accesorios de PVC. El ensamble de Inventor está en [`DiseñoGripper/CAD/Gripper_Neumatico_Cain.iam`](DiseñoGripper/CAD/Gripper_Neumatico_Cain.iam).
- En RAPID es la herramienta `Gripper_Cain_1`: TCP a 79,3 mm en X y 182,3 mm en Z de la brida, girado 30° alrededor de Y, con 1 kg de masa.
- La acciona una electroválvula en una salida digital: `DO_05` en el robot físico y `DO_01` en la simulación. `SET` cierra y `RESET` abre.
- Después de cerrar o abrir, el programa espera 3 s antes de moverse.
- La pinza no tiene sensor de posición: la HMI muestra el estado de la salida, no si la pieza quedó sujeta.

---

## 16. RobotStudio y controlador físico

### Señales de cada controlador

| Función | CAIN virtual | CAIN físico |
|---|---|---|
| Dirección de la banda | `FWD_Conveyor` | `DIR_Conveyor` |
| Habilitación de la banda | `BWD_Conveyor` | `ENA_Conveyor` |
| Pinza | `DO_01` | `DO_05` |

### Preparar la estación virtual

1. Trabaja sobre una **copia** de la estación. Así el original del laboratorio queda intacto.
2. En `T_ROB1`, reemplaza `Module1` por `RAPID/virtual/Module1.mod`. Comprueba que compile y que existan las señales, la herramienta y los workobjects.
3. Arranca el **ABB IoT Gateway** como administrador, agrega el controlador y publica las variables RAPID del módulo y las señales de E/S.
4. En el gateway, marca como confiable el certificado del cliente.
5. Ejecuta `main` desde el principio (PP a Main) y conecta la HMI con el perfil **Virtual · CAIN**.

### Controlador físico

- Carga `RAPID/fisico/Module1.mod`. Antes de mover el robot, valida el TCP, las referencias, `Workobject_5` (Z −117 mm) y las trayectorias a baja velocidad.
- Usa primero **Físico · solo lectura** para comprobar que todas las variables y señales se leen bien.
- Pasa a **Físico · operación** solo con el área despejada y alguien en el FlexPendant.
- El alias del repositorio es `IRC5_CAIN_EJEMPLO`. La lista de controladores autorizados en `scripts/communication/abb.py`, el perfil en `config/hmi.json` y la identificación en `scripts/hmi/ventana.py` deben coincidir con tu instalación.

---

## 17. Pruebas automáticas

```powershell
cd Codigo
.\.venv\Scripts\python.exe -m unittest discover
```

Son 58 pruebas y no necesitan cámara, robot ni gateway: usan dobles de prueba del cliente OPC UA y Qt fuera de pantalla.

| Archivo | Qué cubre |
|---|---|
| `test_vision.py` | Detección, agarre, homografía y proyección a mm |
| `test_hmi.py` | Ventana, perfiles, permisos, calibración, ciclo y recuperación |
| `test_banda.py` | Secuencia de la banda, lecturas de confirmación y rechazos |
| `test_tabla.py` | Copia de la tabla de piezas a Excel, separadores y valores no válidos |

En Linux o en un servidor sin pantalla, antes de ejecutarlas define `QT_QPA_PLATFORM=offscreen`.

---

## 18. Resultados en la celda real

- **Calibración:** se midieron las cuatro esquinas con el TCP. La lectura del FlexPendant en P4 (X 338,3 mm, Y −789,9 mm, Z −117 mm) coincide con el plano guardado.
- **Visión en vivo:** la HMI corrió con YOLO activo sobre la cámara de la celda. Las piezas aparecían en la tabla con X e Y en mm y su estado de agarre.
- **Recogidas:** Caín recogió piezas de la banda y las llevó a su compartimento. Hay videos de la operación y de la simulación en RobotStudio.
- **Fallas observadas:** cuando un codo quedaba pegado a un acople, la pinza no lograba sujetarlo. Esto motivó las mejoras de la sección 20.

---

## 19. Seguridad y límites conocidos

- La HMI es una **parada operativa**: **Detener** no interrumpe una trayectoria ya enviada ni sustituye la parada de emergencia ni las protecciones del robot.
- Ante una desconexión, un error o una falta de confirmación, revisa el estado del controlador y los números de orden antes de volver a empezar. No hay reintentos automáticos de movimiento.
- La homografía no corrige la altura de las piezas, la distorsión del lente ni las dimensiones reales de la pinza.
- La orientación de la pinza es fija por clase: el ángulo que calcula la visión todavía no se usa en Module1.
- La banda no tiene realimentación de movimiento, y la pinza no tiene sensor de agarre.
- Si dos centros de la misma clase quedan a menos de 15 mm, pueden contarse como la misma pieza dentro de un lote.
- Usa HTTP para la cámara solo en una red de confianza.

---

## 20. Posibles mejoras

1. **Separar las piezas.** Que el Pincher P1 las deje sueltas y que la HMI descarte agarres con otra pieza al lado.
2. **Bajar en línea recta.** Hacer el último tramo con `MoveL` para que la pinza no empuje la pieza al acercarse.
3. **Girar la pinza.** Usar el ángulo que ya calcula la visión para alinear los dedos con el eje de la pieza.
4. **Confirmar el agarre.** Agregar un sensor en la pinza para saber si la pieza quedó sujeta, reintentar y acortar las esperas fijas de 3 s.
5. **Medir mejor.** Usar las medidas reales de los dedos, compensar la altura de las piezas y la distorsión del lente, y reducir los falsos positivos sobre el fondo con más fotos.
6. **Completar la línea.** Inventario, marca de lote CLASIFICADO y transferencia confirmada a la estación 2.

---

## 21. Utilidades y scripts adicionales

| Script | Qué hace |
|---|---|
| `scripts/main/yolo_camara_en_vivo.py <url o índice>` | Visor YOLO independiente. Arrastra para recortar; R imagen completa, B recorte inicial, M modo, S captura, Q salir. |
| `scripts/main/main.py` | Demo de visión con marcadores ArUco; guarda `entrada.png`, `vista.png` y `resultado.json` en `runs/vision`. |
| `scripts/main/marcadores.py` | Regenera la hoja de marcadores ArUco. |
| `scripts/main/comunicacion_opcua.py <resultado.json> <id> [--probar-opc]` | Muestra o envía una pieza a `VisionPrueba`. |
| `scripts/robot/generar_certificado.py` | Crea la identidad OPC UA del cliente. |
| `scripts/robot/prueba_conexion.py`, `prueba_opcua.py` | Comprueban la conexión con el gateway. |
| `scripts/robot/explorar_robot.py` | Recorre y lista los nodos publicados. |
| `scripts/robot/prueba_posicion.py` | Lee las articulaciones. |
| `scripts/robot/prueba_io.py` | Lee y escribe señales de E/S. |
| `scripts/robot/prueba_rapid.py`, `prueba_handshake.py` | Leen y escriben variables RAPID. |
| `scripts/robot/prueba_movimiento.py` | Pide un desplazamiento de 10 mm en Z. Úsalo solo en la estación virtual. |
| `scripts/ejemplos/aplicar.py`, `agarres.py` | Procesan las fotos de `ejemplos_vision`. |

---

## 22. Solución de problemas

| Síntoma | Causa probable | Qué hacer |
|---|---|---|
| El gateway muestra "Access Denied" | Falta de permisos en Windows | Ejecuta el ABB IoT Gateway como administrador o dale permisos a su carpeta. |
| La HMI no conecta por OPC UA | Certificado no confiable o URL incorrecta | Marca como confiable el certificado del cliente, revisa `server_cert.der` y la URL en `comunicacion_opcua.py`. |
| La HMI no encuentra una variable o señal al conectar | El módulo cargado no es la versión HMI, o no se publicó en el gateway | Carga `virtual/` o `fisico/Module1.mod` y publica sus variables. |
| Se rechaza la escritura de una señal | El gateway la expone solo en lectura | Habilita la escritura en el gateway o cambia la señal en RobotStudio. |
| El robot no arranca con la orden | `main` no está esperando, o la banda está habilitada | Pon el PP en `main`, ejecuta y deshabilita la banda. |
| "Orden fuera de ventana" o "Orden interrumpida" | Quedó una orden sin cerrar | Usa **Restablecer ciclo** en la HMI. En la estación virtual también sirve `DescartarOrdenVirtual` con la HMI desconectada. |
| "No se pudo validar alcance" | El punto de la visión está fuera del alcance | Revisa la calibración, el `Workobject_5` y que la pieza esté dentro de la zona. |
| Las coordenadas no coinciden con el robot | Cámara movida o marco equivocado | Calibra de nuevo y elige el marco correcto (Base o Workobject_5). |
| La tabla muestra X e Y vacíos | Sin homografía o sin agarre válido | Carga o calcula el plano; revisa el estado de agarre de la pieza. |

---

<sub>Proyecto académico del LabSIR, Universidad Nacional de Colombia. El repositorio no incluye credenciales, certificados ni datos privados de los equipos del laboratorio.</sub>
