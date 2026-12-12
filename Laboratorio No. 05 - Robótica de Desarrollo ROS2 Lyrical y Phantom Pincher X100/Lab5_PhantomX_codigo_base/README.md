# Laboratorio No. 05 — Phantom X Pincher X100 con ROS 2 Lyrical Luth y RViz

Robótica 2026-II · Universidad Nacional de Colombia

**Integrantes:** _(nombre 1)_ · _(nombre 2)_

Este repositorio contiene la solución del Laboratorio 5: control articular, calibración, límites seguros, movimientos simultáneos, secuenciales e interpolados, cinemática directa e inversa, enseñanza y repetición de poses, trazado de figuras y la coreografía final del Phantom X Pincher X100. Todo está desarrollado en **ROS 2 Lyrical Luth** sobre **Ubuntu 26.04 LTS** con **Python 3**, como exige la guía. No se usa ROS Humble.

---

## Tabla de contenidos

1. [Descripción de la solución](#1-descripción-de-la-solución)
2. [Arquitectura](#2-arquitectura)
3. [Estructura del repositorio](#3-estructura-del-repositorio)
4. [Condiciones de operación y cómo se garantizan](#4-condiciones-de-operación-y-cómo-se-garantizan)
5. [Diagrama de flujo de las acciones del robot](#5-diagrama-de-flujo-de-las-acciones-del-robot)
6. [Desarrollo por actividad](#6-desarrollo-por-actividad)
7. [Cinemática directa](#7-cinemática-directa)
8. [Cinemática inversa](#8-cinemática-inversa)
9. [Trayectorias](#9-trayectorias)
10. [Instalación, compilación y ejecución](#10-instalación-compilación-y-ejecución)
11. [Datos, resultados y gráficas](#11-datos-resultados-y-gráficas)
12. [Plano de planta](#12-plano-de-planta)
13. [Videos](#13-videos)
14. [Lista de entregables](#14-lista-de-entregables)
15. [Conclusiones individuales](#15-conclusiones-individuales)

---

## 1. Descripción de la solución

La guía pide que las actividades se implementen **con código propio a partir de los paquetes de los repositorios base**. Por eso la solución se divide en dos capas:

- **Capa del curso (sin modificar).** Los paquetes `pincher_control` y `pincher_description` del repositorio [Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical](https://github.com/labsir-un/Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical). El nodo `pincher_controller` habla con los servomotores DYNAMIXEL mediante DynamixelSDK. Recibe objetivos articulares en radianes por `/pincher/command` (`sensor_msgs/JointState`) y publica la posición leída de los motores en `/joint_states`. `robot_state_publisher` convierte esos estados en TF, y RViz los dibuja.
- **Capa propia: el paquete `lab5_pincher`.** Es un cliente de ese controlador. Nunca escribe registros de los motores: solo publica comandos y lee estados. Esto permite probar cada actividad primero en RViz (`use_hardware:=false`) y luego en el robot real (`use_hardware:=true`) con el mismo código.

Principios de diseño:

- **Un solo punto de contacto con ROS.** La clase `PincherIO` (`robot_io.py`) concentra la publicación de comandos, la lectura de estados, los límites seguros, la corrección de cero y el control de saltos. Las actividades no publican directamente, así que ninguna puede saltarse las reglas de seguridad.
- **Matemática separada de ROS.** La cinemática (`kinematics.py`), las trayectorias (`trajectories.py`), la planeación del trazado (`trazado.py`) y la validación de la coreografía (`coreografia.py`) son Python puro con NumPy. Se pueden probar sin robot y sin ROS.
- **Configuración fuera del código.** Los límites, la calibración, las poses enseñadas y la coreografía viven en archivos YAML de la carpeta de datos (`~/lab5_datos`). Los programas de las actividades 5, 6 y 13 escriben en ellos y el resto los lee.
- **Unidades.** Las actividades trabajan en **grados**, como la guía. La conversión a radianes ocurre solo en `PincherIO.send()`. Los signos son los del modelo URDF del curso, es decir, los mismos que muestra RViz.

## 2. Arquitectura

```mermaid
flowchart LR
    subgraph curso["Paquetes del curso (repositorio base)"]
        CTRL["pincher_controller<br/>(control_servo.py)"]
        RSP["robot_state_publisher<br/>(pincher_description)"]
        RVIZ["RViz2"]
        HW[("Servos DYNAMIXEL<br/>vía U2D2 / USB")]
    end
    subgraph propio["Paquete propio: lab5_pincher"]
        ACT["actNN_*.py<br/>(una por actividad)"]
        IO["PincherIO<br/>límites · offsets · saltos"]
        KIN["kinematics.py<br/>trajectories.py<br/>trazado.py"]
        YAML[("~/lab5_datos<br/>limites · calibracion<br/>poses · coreografia")]
    end
    ACT --> IO
    ACT --> KIN
    IO <--> YAML
    IO -- "/pincher/command<br/>JointState [rad]" --> CTRL
    CTRL -- "/joint_states" --> IO
    CTRL -- "/joint_states" --> RSP
    RSP -- "/tf" --> RVIZ
    CTRL <-- "Goal / Present Position" --> HW
    ACT -- "/lab5/trazo (Marker)" --> RVIZ
```

| Interfaz | Tipo | Uso |
|---|---|---|
| `/pincher/command` | `sensor_msgs/JointState` | Posición objetivo por nombre de articulación (`waist`, `shoulder`, `elbow`, `wrist`, `gripper`), en radianes |
| `/joint_states` | `sensor_msgs/JointState` | Posición medida (o simulada) que se usa para registrar el error |
| `/tf` | TF2 | Pose del frame `gripper_bar` para comparar la cinemática directa con RViz |
| `/lab5/trazo` | `visualization_msgs/Marker` | Línea del trazado virtual en RViz (Actividad 14) |
| `/pincher/software_stop` | `std_srvs/Trigger` | Parada de software del controlador del curso |

## 3. Estructura del repositorio

```text
phantom_ws/
├── README.md
├── .gitignore                    # excluye build/, install/ y log/
└── src/
    ├── pincher_control/          # repositorio base del curso
    ├── pincher_description/      # repositorio base del curso (URDF, mallas, RViz)
    └── lab5_pincher/             # paquete propio
        ├── package.xml · setup.py · setup.cfg
        ├── config/               # plantillas que se copian a ~/lab5_datos
        │   ├── limites.yaml
        │   ├── calibracion.yaml
        │   ├── poses.yaml
        │   └── coreografia.yaml
        └── lab5_pincher/
            ├── robot_io.py       # PincherIO: único punto de contacto con ROS
            ├── config.py         # carpeta de datos y archivos YAML
            ├── kinematics.py     # DH, cinemática directa e inversa
            ├── trajectories.py   # lineal, cúbica, quíntica, senoidal, keyframes
            ├── trazado.py        # planeación cartesiana del dibujo
            ├── figuras.py        # triángulo, cuadrado, círculo y letras
            ├── coreografia.py    # validación de la coreografía
            ├── plotting.py       # gráficas para el informe
            ├── _util.py          # utilidades comunes de consola
            └── act02 … act15     # un programa por actividad
```

## 4. Condiciones de operación y cómo se garantizan

La sección 4 de la guía fija cinco condiciones. Cada una se cumple en el código, no solo por procedimiento:

| Condición de la guía | Implementación |
|---|---|
| Iniciar y finalizar cada prueba en una posición segura | Los programas llaman a `go_safe()` al empezar y al terminar. La coreografía se rechaza si su primer o último keyframe no es la pose segura. |
| Respetar los límites articulares | `PincherIO.send()` lanza `LimitError` ante cualquier valor fuera de `limites.yaml`, y `run()` revisa la trayectoria completa **antes** de mover. |
| Movimientos amplios con trayectorias interpoladas | `send()` rechaza saltos mayores a `salto_maximo_deg` (8° por defecto) entre dos comandos seguidos. La única forma de hacer un movimiento grande es `move_to()`, que interpola con un polinomio quíntico. |
| No sujetar el robot mientras está energizado | Ningún programa desactiva el torque para mover el brazo con la mano. La enseñanza de poses (Actividad 13) se hace con comandos. |
| Verificar cada movimiento antes del robot real | Todo se corre primero con `use_hardware:=false` y RViz. El trazado (`--solo-plan`) y la coreografía (`--prueba`) tienen un modo que valida y grafica sin mover. |

## 5. Diagrama de flujo de las acciones del robot

Todas las actividades comparten este flujo. Cambia solo la forma de generar la trayectoria (un ángulo, cinco configuraciones, una senoidal, puntos cartesianos con IK o keyframes de la canción).

```mermaid
flowchart TD
    A([Inicio]) --> B[Cargar limites.yaml y calibracion.yaml]
    B --> C{¿Llega /joint_states?}
    C -- no --> C1[/Error: lanzar pincher_system.launch.py/] --> Z([Fin])
    C -- sí --> D[Mover a la pose segura con trayectoria quíntica]
    D --> E[Generar objetivo o trayectoria de la actividad]
    E --> F{¿Todos los puntos dentro de los límites?}
    F -- no --> F1[/Rechazar y reportar la articulación y el valor/] --> Y
    F -- sí --> G[Enviar punto a /pincher/command a 50 Hz<br/>con corrección de cero]
    G --> H[Leer /joint_states y registrar deseado vs medido]
    H --> I{¿Quedan puntos y no hay orden de parada?}
    I -- sí --> G
    I -- no --> J[Guardar CSV, tabla Markdown y gráficas]
    J --> Y[Volver a la pose segura]
    Y --> Z
```

## 6. Desarrollo por actividad

Cada actividad se ejecuta con `ros2 run lab5_pincher <programa>`. Los resultados quedan en `~/lab5_datos/resultados/<actividad>_<fecha>/`.

### Actividad 1. Preparación del robot

Es un procedimiento físico y no necesita código propio. El robot se ubica en posición segura, se revisan las conexiones y se lanza el sistema del curso. Antes de energizar se comprueba que el modelo de RViz coincide con la posición física:

```bash
ros2 launch pincher_control pincher_system.launch.py motor_model:=ax12a use_hardware:=true start_gui:=false
```

### Actividad 2. Identificación de motores y articulaciones — `act02_identificar`

El programa mueve cada articulación +15° desde la referencia y la regresa. En cada paso pregunta hacia dónde giró y al final imprime la tabla de la guía en Markdown. Los IDs DYNAMIXEL se leen del controlador con `ros2 param get /pincher_controller dxl_ids`.

| Articulación | ID | Referencia | Sentido positivo | Función |
|---|---|---|---|---|
| Base | _por medir_ | 0° | _por medir_ | Gira todo el brazo alrededor del eje vertical |
| Hombro | _por medir_ | 0° | _por medir_ | Inclina el brazo superior |
| Codo | _por medir_ | 0° | _por medir_ | Inclina el antebrazo |
| Muñeca | _por medir_ | 0° | _por medir_ | Orienta la pinza |
| Pinza | _por medir_ | 0° | _por medir_ | Abre y cierra los dedos |

### Actividad 3. Medición del robot

Las dimensiones se tomaron del modelo `robot.xacro` del curso, que a su vez se construyó con los STL del repositorio de modelos 3D, y se contrastan con calibrador sobre el robot real. Son las que usa `kinematics.py`:

| Dimensión | Símbolo | Valor modelo [mm] | Valor medido [mm] |
|---|---|---:|---:|
| Altura del eje del hombro sobre la base | $d_1$ | 89.45 | _por medir_ |
| Brazo superior, tramo vertical | $L_2$ | 101.0 | _por medir_ |
| Brazo superior, desfase horizontal | $L_m$ | 31.5 | _por medir_ |
| Hombro → codo (efectiva) | $\ell_2=\sqrt{L_2^2+L_m^2}$ | 105.8 | — |
| Codo → muñeca | $L_3$ | 101.0 | _por medir_ |
| Muñeca → TCP (`gripper_bar`) | $L_4$ | 119.0 | _por medir_ |

El brazo superior tiene forma de L. Por eso en $q_2=0$ no queda vertical, sino inclinado $\beta=\operatorname{atan2}(L_2,L_m)=72.68°$ sobre la horizontal. _(Agregar aquí el diagrama con dimensiones, ejes de movimiento y sistemas coordenados.)_

### Actividad 4. Movimiento individual — `act04_individual`

- **Modo interactivo:** se escribe `<articulación> <ángulo>` (por ejemplo `codo -20`), el programa mueve solo esa articulación con trayectoria quíntica e imprime la posición medida.
- **Modo `--auto`:** cada articulación visita tres posiciones dentro de sus límites (50 % del rango negativo, 50 % y 80 % del rango positivo) y vuelve a la referencia, como pide la guía. Guarda CSV y gráfica.

### Actividad 5. Calibración de cero y error articular — `act05_calibracion`

Por articulación se envían cinco posiciones repartidas en el 80 % del rango seguro. Tras cada una se esperan 1,5 s para que el servo se asiente y se promedia la posición medida durante 0,5 s. Con esas muestras se calcula:

$$e_q = q_{\text{deseado}} - q_{\text{medido}}, \qquad e_{\max}=\max|e_q|, \qquad \bar e=\tfrac{1}{5}\textstyle\sum e_q$$

El **desplazamiento de cero** es $\bar e$. La corrección (opción `--guardar`) lo escribe en `calibracion.yaml`, y desde ahí `PincherIO` envía $q_{\text{comando}} = q_{\text{deseado}} + \bar e$. Con `--verificar` se repite la medición con la corrección aplicada para mostrar que el error baja. La calibración se mide **sin** corrección y en el robot real: en modo simulado el error siempre es cero. Salidas: `calibracion.csv`, `calibracion.png` (medida contra deseada con la recta ideal) y `tabla.md`.

### Actividad 6. Límites seguros — `act06_limites`

Exploración manual en pasos pequeños: `+` y `-` mueven la articulación 2° (el paso se puede cambiar con `paso`), e `inf` y `sup` marcan el límite encontrado justo antes del tope mecánico. Durante la exploración solo se aplican los límites del URDF (±150°, pinza ±90°). Al terminar se resta un margen de seguridad (5° por defecto), se valida que el rango siga siendo positivo y se escribe `limites.yaml`. Desde ese momento **todos** los programas rechazan valores fuera de estos límites, como exige la guía.

| Articulación | Límite inferior | Límite superior | Margen de seguridad |
|---|---|---|---|
| Base | _por medir_ | _por medir_ | 5° |
| Hombro | _por medir_ | _por medir_ | 5° |
| Codo | _por medir_ | _por medir_ | 5° |
| Muñeca | _por medir_ | _por medir_ | 5° |
| Pinza | _por medir_ | _por medir_ | 5° |

### Actividad 7. Movimiento simultáneo — `act07_simultaneo`

Las cinco configuraciones de la guía se ejecutan con una sola trayectoria quíntica de duración $T$ para las cinco articulaciones, así que todas arrancan y llegan a la vez. Antes de mover se revisa cada configuración contra los límites. Si una no es segura, no se ejecuta; con `--ajustar` se recorta al límite y la tabla registra la justificación. Para cada configuración se reporta la posición medida y el TCP calculado con la cinemática directa.

| # | Configuración [°] | TCP (cinemática directa) [mm] |
|---|---|---|
| 1 | 0, 0, 0, 0, 0 | (251.5, 0.0, 190.5) |
| 2 | 25, 25, 20, −20, 0 | (227.0, 105.9, 46.0) |
| 3 | −35, 35, −30, 30, 0 | (230.9, −161.7, 77.1) |
| 4 | 85, −20, 55, 25, 0 | (12.0, 136.8, 34.1) |
| 5 | 80, −35, 55, −45, 0 | (29.6, 168.0, 206.0) |

La configuración 4 deja el TCP a 34 mm del plano de la base y casi sobre ella: hay que revisarla en RViz contra la mesa y los soportes antes de correrla en el robot real.

### Actividad 8. Movimiento secuencial — `act08_secuencial`

La misma configuración se alcanza de dos formas desde la pose segura. En la simultánea todas las articulaciones se mueven en $T$. En la secuencial se mueven base, hombro, codo, muñeca y pinza, una tras otra, cada una en $T_j$. La comparación usa la posición **medida**:

- **Tiempo de ejecución:** duración real de cada registro.
- **Trayectoria del TCP:** cinemática directa sobre cada muestra medida. Se reporta la longitud recorrida frente a la distancia en línea recta y se grafica en 3D y en planta.
- **Suavidad:** jerk RMS del TCP. El movimiento secuencial se detiene entre articulaciones y recorre un camino en "escalera", más largo que el simultáneo.

### Actividad 9. Interpolación — `act09_interpolacion`

Entre dos configuraciones alejadas A y B se ejecutan tres métodos con la misma duración (sección 9): lineal, cúbico y quíntico. Se grafican posición, velocidad y aceleración planeadas, más la posición medida. La tabla compara velocidad, aceleración y jerk máximos. Para la interpolación lineal se agrega reposo antes y después: así aparece el salto de velocidad al arrancar y al frenar, que en el robot se nota como un golpe.

### Actividad 10. Trayectoria senoidal — `act10_sinusoide`

Se ejecuta $q(t)=q_0+A\sin(2\pi f t)$ en una articulación con dos amplitudes y dos frecuencias, es decir, cuatro pruebas. Las que no caben en los límites ($q_0\pm A$) se omiten. Para cada prueba se grafica deseado contra medido y se calcula:

$$e_{\max}=\max_k|q_d(t_k)-q_m(t_k)|, \qquad \text{RMSE}=\sqrt{\tfrac{1}{N}\textstyle\sum_k \big(q_d(t_k)-q_m(t_k)\big)^2}$$

Al subir la frecuencia, el servo se retrasa respecto a la referencia y el error crece.

### Actividad 11. Cinemática directa — `act11_fk`

Imprime la tabla DH (sección 7) y evalúa $x, y, z, \text{roll}, \text{pitch}, \text{yaw}$ para las cinco configuraciones de la Actividad 7. Con `--robot` lleva el robot a cada una y compara la posición calculada con la del frame `gripper_bar` en TF, que es lo que dibuja RViz.

### Actividad 12. Cinemática inversa — `act12_ik`

Recibe $x, y, z$ en mm y $\theta$ en grados (sección 8), calcula **todas** las soluciones y las muestra en una tabla. Cada solución se marca como codo arriba o codo abajo, con la base al frente o girada 180°. Las que violan los límites se descartan indicando la articulación culpable. Si el punto no es alcanzable, el programa lo informa. De las válidas ejecuta la más cercana a la configuración actual y verifica el resultado con cinemática directa. `--prueba` corre cinco puntos cartesianos distintos:

| x, y, z [mm] | θ [°] | Solución elegida q1..q4 [°] |
|---|---|---|
| 200, 0, 150 | 0 | 0.0, −22.5, 48.8, −26.3 |
| 150, 100, 100 | 30 | 33.7, −27.0, 46.8, 10.2 |
| 180, −80, 60 | 60 | −24.0, 4.6, 9.5, 45.9 |
| 130, 0, 40 | 90 | 0.0, 1.3, 16.4, 72.3 |
| 100, 150, 120 | 45 | 56.3, −19.7, 14.6, 50.1 |

### Actividad 13. Enseñanza y repetición — `act13_ensenanza`

Consola con comandos para mover (`mover`, `jog`), guardar con nombre (`guardar`), listar, borrar, cambiar el tiempo de transición (`tiempo`), reproducir en el orden registrado (`reproducir [veces]`) y detener (`detener`). La reproducción corre en un hilo aparte que revisa una bandera de parada en cada punto, así que `detener` funciona en medio de un movimiento. Las poses se guardan en `poses.yaml` (formato YAML, como pide la guía). Se guarda la pose **comandada**, no la medida, para que la corrección de cero no se acumule al repetir. La guía pide al menos ocho poses.

### Actividad 14. Trazado de una figura — `act14_trazado`

La trayectoria se define con puntos cartesianos y se resuelve con la cinemática inversa:

1. La figura (triángulo, cuadrado, círculo de 36 puntos o iniciales con letras de `figuras.py`) se escala y se ubica en un plano horizontal de altura $z$, con la herramienta inclinada $\theta$ (90° = vertical).
2. Cada trazo se completa con aproximación, bajada, dibujo y subida de la pluma, y se densifica cada 2 mm.
3. Se resuelve la IK de **todos** los puntos antes de mover. Si alguno no es alcanzable, viola límites o provoca un salto articular mayor a 5° (cambio de rama de la IK), no se mueve nada y se informa el punto.
4. Los tiempos salen de la velocidad de trazo (20 mm/s por defecto).
5. Mientras dibuja, publica en `/lab5/trazo` la línea que recorre el TCP medido (roja) sobre el plan (gris). Así funciona el trazado virtual en RViz.

Con marcador real, el largo extra de la punta se pasa con `--herramienta` y se suma a $L_4$ en la cinemática.

### Actividad 15. Coreografía — `act15_coreografia`

La coreografía es una lista de keyframes `{t, q}` en `coreografia.yaml`. Cada uno dice dónde debe estar el robot en qué segundo de la canción. Entre keyframes se usa interpolación quíntica, que pasa por cada pose exactamente en su tiempo. Antes de ejecutar, el programa valida los requisitos de la guía:

- empieza y termina en la pose segura;
- dura al menos 45 s;
- cada una de las cinco articulaciones recorre al menos 10°;
- todos los keyframes están dentro de los límites seguros;
- aviso si alguna articulación supera 150 °/s.

Al ejecutar cuenta 3-2-1 y arranca el audio con `ffplay` en el mismo instante que la trayectoria, sin intervención manual. Si se desfasa, se compensa con `retraso_audio_s`. Los tiempos de los keyframes se ajustan marcando los momentos identificables de la canción en un editor de audio.

## 7. Cinemática directa

### Parámetros Denavit-Hartenberg (convención estándar)

| $i$ | $\theta_i$ | $d_i$ [mm] | $a_i$ [mm] | $\alpha_i$ |
|---|---|---:|---:|---|
| 1 | $q_1$ | 89.45 | 0 | −90° |
| 2 | $q_2-\beta$ | 0 | 105.80 | 0 |
| 3 | $q_3+\beta$ | 0 | 101.00 | 0 |
| 4 | $q_4$ | 0 | 119.00 | 0 |

con $\beta=\operatorname{atan2}(101,\,31.5)=72.68°$. Los desfases $-\beta$ y $+\beta$ hacen que $q=0$ coincida con el cero del URDF del curso: brazo superior casi vertical, antebrazo y pinza horizontales hacia $+X$. $q_2$, $q_3$ y $q_4$ positivos inclinan el brazo hacia abajo.

$$^{i-1}T_i=\begin{bmatrix}\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i\\ \sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i\\ 0 & \sin\alpha_i & \cos\alpha_i & d_i\\ 0&0&0&1\end{bmatrix},\qquad {}^0T_{TCP}={}^0T_1\,{}^1T_2\,{}^2T_3\,{}^3T_4\,T_{\text{herr}}$$

$T_{\text{herr}}$ es una rotación fija que deja el frame de la pinza con $x$ hacia donde apunta y $z$ hacia arriba en $q=0$. Con ese frame, $\text{roll}=0$, $\text{pitch}=\theta$ (inclinación de la pinza) y $\text{yaw}=q_1$, lo que hace fácil leer la orientación. Los ángulos se extraen con la convención ZYX de URDF y RViz.

### Forma cerrada (la misma respuesta, más fácil de interpretar)

$$r=\ell_2\cos(\beta-q_2)+L_3\cos(q_2+q_3)+L_4\cos(q_2+q_3+q_4)$$
$$z=d_1+\ell_2\sin(\beta-q_2)-L_3\sin(q_2+q_3)-L_4\sin(q_2+q_3+q_4)$$
$$x=r\cos q_1,\qquad y=r\sin q_1,\qquad \theta=q_2+q_3+q_4$$

### Validación

- La cadena DH se comparó con la cadena de transformaciones de `robot.xacro` en 2000 configuraciones al azar. Posición y orientación coinciden hasta el redondeo numérico, del orden de $10^{-16}$ m.
- `act11_fk --robot` compara en línea con TF, la posición que dibuja RViz.

## 8. Cinemática inversa

Entrada: $(x, y, z, \theta)$, con $\theta$ la inclinación de la pinza respecto a la horizontal, positiva hacia abajo.

1. **Base.** $q_1=\operatorname{atan2}(y,x)$ y $r=\sqrt{x^2+y^2}$. Hay una segunda familia con la base girada 180°: $q_1+\pi$, $r\to -r$ y $\theta\to\pi-\theta$, con el brazo inclinado hacia atrás.
2. **Muñeca.** Se retrocede el largo de la herramienta en la dirección de la pinza:
   $$w_r=r-L_4\cos\theta,\qquad w_z=z+L_4\sin\theta,\qquad u=w_r,\; v=w_z-d_1$$
3. **Brazo de dos eslabones** ($\ell_2$, $L_3$) hasta la muñeca:
   $$\cos\delta=\frac{u^2+v^2-\ell_2^2-L_3^2}{2\,\ell_2 L_3}$$
   Si $|\cos\delta|>1$, el punto **no es alcanzable** y se informa. Las dos soluciones $\delta=\pm\arccos(\cdot)$ son codo arriba y codo abajo:
   $$\alpha=\operatorname{atan2}(v,u)-\operatorname{atan2}(L_3\sin\delta,\;\ell_2+L_3\cos\delta)$$
   $$q_2=\beta-\alpha,\qquad q_3=-(\alpha+\delta)-q_2,\qquad q_4=\theta-q_2-q_3$$
   El codo se clasifica como "arriba" si queda a la izquierda del vector hombro→muñeca.
4. **Filtro y elección.** De hasta cuatro soluciones se descartan las que violan `limites.yaml`. Se ejecuta la válida que minimiza $\sum_i|q_i-q_i^{\text{actual}}|$.
5. **Verificación.** Cada solución se pasa por la cinemática directa. En las pruebas automáticas, 3000 configuraciones al azar se recuperaron todas, con error menor a $10^{-15}$ m.

## 9. Trayectorias

Con $s=t/T\in[0,1]$ y $\Delta q=q_f-q_0$:

| Método | $q(t)$ | Velocidad en los extremos | Aceleración en los extremos |
|---|---|---|---|
| Lineal | $q_0+\Delta q\,s$ | salta de 0 a $\Delta q/T$ | impulso |
| Cúbica | $q_0+\Delta q\,(3s^2-2s^3)$ | 0 | $\pm 6\Delta q/T^2$ |
| Quíntica | $q_0+\Delta q\,(10s^3-15s^4+6s^5)$ | 0 | 0 |

`move_to()` usa la quíntica por defecto: es la única que arranca y frena sin saltos de velocidad ni de aceleración. Los puntos se envían a 50 Hz (`frecuencia_hz`) con temporización por reloj monotónico, así que un retraso en un ciclo no se acumula. La duración por defecto de un movimiento es $\max|\Delta q| / 45\,°/s$, con un mínimo de 1 s.

## 10. Instalación, compilación y ejecución

### Requisitos

Ubuntu 26.04 LTS, ROS 2 Lyrical Luth Desktop y las dependencias del repositorio base, más `python3-numpy`, `python3-matplotlib`, `python3-yaml` y `ffmpeg` (para el audio de la coreografía).

### Compilación

```bash
source /opt/ros/lyrical/setup.bash
cd ~/ros2_lyrical/phantom_ws
colcon build --symlink-install
source install/setup.bash
```

### Ejecución

Terminal 1, sistema del curso. Primero sin hardware; luego `use_hardware:=true` y el `motor_model` del robot asignado:

```bash
ros2 launch pincher_control pincher_system.launch.py use_hardware:=false start_gui:=false use_meshes:=true
```

Terminal 2, la actividad:

| Actividad | Comando |
|---|---|
| 2 | `ros2 run lab5_pincher act02_identificar` |
| 4 | `ros2 run lab5_pincher act04_individual` · `--auto` |
| 5 | `ros2 run lab5_pincher act05_calibracion` · `--guardar` · `--verificar` |
| 6 | `ros2 run lab5_pincher act06_limites --margen 5` |
| 7 | `ros2 run lab5_pincher act07_simultaneo --T 3` |
| 8 | `ros2 run lab5_pincher act08_secuencial --config 2` |
| 9 | `ros2 run lab5_pincher act09_interpolacion --A "-60 20 -20 20 0" --B "60 -20 40 -30 20"` |
| 10 | `ros2 run lab5_pincher act10_sinusoide --articulacion 1 --amplitudes 10 25 --frecuencias 0.2 0.5` |
| 11 | `ros2 run lab5_pincher act11_fk --tabla --robot` |
| 12 | `ros2 run lab5_pincher act12_ik` · `--prueba` |
| 13 | `ros2 run lab5_pincher act13_ensenanza` |
| 14 | `ros2 run lab5_pincher act14_trazado --figura iniciales --texto AB` |
| 15 | `ros2 run lab5_pincher act15_coreografia --prueba` · `--audio cancion.mp3` |

Orden recomendado: la Actividad 6 va justo después de la 4, porque todas las demás dependen de los límites seguros. La 5 va después de la 6.

## 11. Datos, resultados y gráficas

```text
~/lab5_datos/
├── limites.yaml          # Actividad 6 (lo leen todas)
├── calibracion.yaml      # Actividad 5
├── poses.yaml            # Actividad 13
├── coreografia.yaml      # Actividad 15
└── resultados/
    └── actNN_AAAAMMDD_HHMMSS/   # CSV, PNG y tabla.md de cada corrida
```

Gráficas que se incluyen en la entrega, todas generadas por los programas:

- **Calibración:** `act05_*/calibracion.png`
- **Interpolación:** `act09_*/comparacion_metodos.png` y `*_medido.png`
- **Trayectoria senoidal:** `act10_*/A*_f*.png`
- **Comparación simultáneo/secuencial:** `act08_*/tcp_comparacion.png`

_(Insertar aquí las imágenes y las tablas `tabla.md` de las corridas en el robot real.)_

## 12. Plano de planta

_(Insertar el plano de planta del puesto de trabajo: ubicación del robot, la mesa, el área de dibujo de la Actividad 14 y la zona de seguridad.)_ Como referencia, la zona de dibujo por defecto está centrada en $x=140$ mm, $y=0$ y mide 50 mm.

## 13. Videos

Todos los videos empiezan con la introducción oficial del laboratorio LabSIR.

- Movimiento individual, simultáneo y secuencial: _(enlace)_
- Enseñanza y repetición de poses: _(enlace)_
- Trazado de la figura: _(enlace)_
- Coreografía completa: _(enlace)_

## 14. Lista de entregables

- [x] Descripción de la solución planteada (secciones 1 a 4)
- [x] Diagrama de flujo de las acciones del robot (sección 5)
- [x] Código fuente (`src/lab5_pincher`)
- [ ] Plano de planta (sección 12)
- [x] Desarrollo de la cinemática directa e inversa (secciones 7 y 8)
- [ ] Gráficas de calibración, interpolación y trayectoria senoidal con el robot real (sección 11)
- [ ] Video de movimientos, enseñanza y trazado (sección 13)
- [ ] Video completo de la coreografía (sección 13)
- [ ] Conclusiones individuales (sección 15)
- [x] Sin carpetas `build`, `install` ni `log` (`.gitignore`)

## 15. Conclusiones individuales

**_(Integrante 1)_:**

**_(Integrante 2)_:**
