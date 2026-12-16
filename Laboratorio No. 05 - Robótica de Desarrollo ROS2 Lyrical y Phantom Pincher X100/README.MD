<div align="center">

<picture>
    <source srcset="https://imgur.com/5bYAzsb.png" media="(prefers-color-scheme: dark)">
    <source srcset="https://imgur.com/Os03JoE.png" media="(prefers-color-scheme: light)">
    <img src="https://imgur.com/Os03JoE.png" alt="Escudo UNAL" width="300px">
</picture>

<h3>Curso de Robótica 2026-II · Grupo 2C</h3>

<h1>Laboratorio No. 05<br>Robótica de Desarrollo — Phantom X Pincher X100 con ROS 2 Lyrical Luth</h1>

<h3>Calibración, límites, trayectorias, cinemática directa e inversa, enseñanza de poses, trazado y coreografía en el robot real</h3>

<h4>Jesús Aragón · Felipe Osorio · Jhon Vargas</h4>

<p>
  <img alt="Ubuntu 26.04 LTS" src="https://img.shields.io/badge/Ubuntu-26.04%20LTS-E95420?logo=ubuntu&logoColor=white">
  <img alt="ROS 2 Lyrical" src="https://img.shields.io/badge/ROS%202-Lyrical%20Luth-22314E?logo=ros&logoColor=white">
  <img alt="Python" src="https://img.shields.io/badge/Python-rclpy-3776AB?logo=python&logoColor=white">
  <img alt="DYNAMIXEL" src="https://img.shields.io/badge/DYNAMIXEL-AX--12A-0A6EBD">
</p>

</div>

---

**Integrantes del equipo:**

- Jesús Manuel Aragón Buitrago
- Andrés Felipe Osorio Ortiz
- Jhon Yunior Vargas Basurco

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
15. [Conclusiones](#15-conclusiones)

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

Se puso el robot en posición segura, se revisaron las conexiones y se lanzó el sistema del curso para comparar RViz con el robot:

```bash
ros2 launch pincher_control pincher_system.launch.py motor_model:=ax12a use_hardware:=true start_gui:=false
```

Con el robot vertical, `/joint_states` daba 0 en todas las articulaciones, pero RViz dibujaba el brazo en L. El modelo del curso usa las mallas `px100_*.stl` del Interbotix PX100, que no es nuestro robot.

| Robot físico | RViz, modelo del curso |
|---|---|
| ![Robot vertical](evidencias/act01/real_vertical.png) | ![RViz con el robot vertical](evidencias/act01/rviz_vertical.png) |

Se cambió la visualización por el modelo `phantomx_pincher_description` del repositorio [KIT_Phantom_X_Pincher_ROS2](https://github.com/labsir-un/KIT_Phantom_X_Pincher_ROS2). El nodo `kit_joint_states` traduce los `/joint_states` del controlador a los nombres de ese modelo. Con eso RViz coincide con el robot:

```bash
ros2 launch lab5_pincher sistema_kit.launch.py
```

| Robot físico | RViz, modelo del KIT |
|---|---|
| ![Robot vertical](evidencias/act01/real_vertical.png) | ![RViz con el modelo del KIT y el robot vertical](evidencias/act01/rviz_kit_vertical.png) |

### Actividad 2. Identificación de motores — `act02_identificar`

El programa mueve cada articulación +15° y la regresa; en cada paso se anotó hacia dónde giró. Los IDs se leyeron con `ros2 param get /pincher_controller dxl_ids`.

| Articulación | ID | Referencia | Sentido positivo | Función |
|---|---|---|---|---|
| Base | 1 | 0° | Antihorario visto desde arriba ($z_0$) | Gira todo el brazo |
| Hombro | 2 | 0° | Antihorario visto desde $z_1$ | Inclina el brazo superior |
| Codo | 3 | 0° | Antihorario visto desde $z_2$ | Inclina el antebrazo |
| Muñeca | 4 | 0° | Antihorario visto desde $z_3$ | Orienta la pinza |
| Pinza | 5 | 0° | Antihorario | Abre y cierra los dedos |

### Actividad 3. Medición del robot

Se midió con el brazo recto vertical, de eje a eje de los servos:

| Dimensión | Símbolo | Valor medido [mm] |
|---|---|---:|
| Mesa → eje de la base | $d_1$ | 80 |
| Base (M1) → hombro (M2) | $l_2$ | 47 |
| Hombro → codo | $l_3$ | 105 |
| Codo → muñeca | $l_4$ | 104 |
| Muñeca → TCP | $l_5$ | 115 |
| Apertura máxima de la pinza | — | 45 |

`kinematics.py` usa estas medidas ($d_1 = 80 + 47 = 127$ mm).

![Diagrama con dimensiones, ejes de movimiento y sistemas coordenados](evidencias/act03/diagrama.png)

El diagrama se hizo en Blender con el modelo del KIT en $q = 0$, con los marcos en convención DH ([`render.sh`](evidencias/act03/render.sh)).

### Actividad 4. Movimiento individual — `act04_individual`

Con `--auto`, cada articulación va al 50 % del rango negativo, al 50 % y al 80 % del positivo, y vuelve a la referencia. Con el modo interactivo se escribe, por ejemplo, `codo -20`. Video en la sección 13.

### Actividad 5. Calibración — `act05_calibracion`

Cada articulación va a cinco posiciones dentro del 80 % de su rango; en cada una se espera 1,5 s y se promedia la lectura 0,5 s. El error es $e_q = q_{\text{deseado}} - q_{\text{medido}}$ y el offset de cero es su promedio. La pinza se repitió aparte (`--articulaciones 5 --T 6`) porque su cable se soltó en la primera corrida.

| Articulación | Error máx [°] | Error prom [°] | Error abs prom [°] | Offset de cero [°] | Pendiente medida/deseada |
|---|---|---|---|---|---|
| Base | 0.36 | +0.23 | 0.23 | +0.23 | 1.000 |
| Hombro | 2.91 | +0.55 | 1.30 | +0.55 | 1.027 |
| Codo | 1.27 | +0.27 | 0.79 | +0.27 | 1.013 |
| Muñeca | 0.28 | +0.12 | 0.23 | +0.12 | 0.998 |
| Pinza | 0.40 | +0.25 | 0.32 | +0.25 | 0.998 |

![Calibración: posición medida contra deseada](evidencias/act05/calibracion.png)

El mayor error está en el hombro, que carga el peso del brazo. Datos: [`calibracion.csv`](evidencias/act05/calibracion.csv).

### Actividad 6. Límites seguros — `act06_limites`

Se movió cada articulación en pasos pequeños hasta justo antes del tope y se marcó ese punto; se usó la versión web `act06_web` (http://localhost:8091). Al guardar se resta un margen de 5° y se escribe `limites.yaml`, que todos los programas respetan. El tope superior de la pinza (110°) lo pone su mecanismo.

| Articulación | Límite inferior | Límite superior | Margen |
|---|---|---|---|
| Base | −145.0° | 145.0° | 5.0° |
| Hombro | −80.0° | 61.0° | 5.0° |
| Codo | −113.0° | 99.0° | 5.0° |
| Muñeca | −96.0° | 90.0° | 5.0° |
| Pinza | −145.0° | 110.0° | 5.0° |

### Actividad 7. Movimiento simultáneo — `act07_simultaneo`

Las cinco configuraciones de la guía se ejecutaron con una trayectoria quíntica de 3 s en la que todas las articulaciones arrancan y llegan a la vez. Ninguna salía de los límites. El TCP se calculó con la FK sobre la posición medida.

| # | Pedida [°] | Medida [°] | TCP medido [mm] |
|---|---|---|---|
| 1 | 0, 0, 0, 0, 0 | 0.0, 0.6, 0.3, 0.1, 0.3 | (4.7, 0.0, 451.0) |
| 2 | 25, 25, 20, −20, 0 | 24.3, 25.8, 20.5, −19.6, 0.3 | (157.3, 71.0, 396.1) |
| 3 | −35, 35, −30, 30, 0 | −34.6, 35.8, −29.3, 29.9, 0.3 | (116.4, −80.3, 408.1) |
| 4 | 85, −20, 55, 25, 0 | 84.8, −19.1, 55.4, 25.2, 0.3 | (11.6, 127.7, 364.9) |
| 5 | 80, −35, 55, −45, 0 | 80.4, −34.9, 55.4, −44.9, 0.3 | (−11.9, −70.2, 415.3) |

![Movimiento simultáneo: posición deseada y medida de cada articulación](evidencias/act07/simultaneo.png)

### Actividad 8. Movimiento secuencial — `act08_secuencial`

La configuración 2 se alcanzó de dos formas: simultánea (3 s) y secuencial (una articulación tras otra, 1,5 s cada una). Se compararon el tiempo, el recorrido del TCP y el jerk.

| Métrica | Simultáneo | Secuencial |
|---|---|---|
| Tiempo de ejecución [s] | 3.00 | 6.00 |
| Recorrido del TCP [mm] | 182.0 | 266.9 |
| Distancia en línea recta [mm] | 174.6 | 181.0 |
| Jerk RMS del TCP, comandado [mm/s³] | 278 | 434 |

El secuencial tarda el doble, recorre un 47 % más y tiene más jerk porque arranca y frena cuatro veces. El jerk con la posición medida no sirve para comparar: el ruido del encoder derivado tres veces lo multiplica por 500.

![Recorrido del TCP: simultáneo y secuencial](evidencias/act08/tcp_comparacion.png)

| Simultáneo | Secuencial |
|---|---|
| ![](evidencias/act08/simultaneo.png) | ![](evidencias/act08/secuencial.png) |

### Actividad 9. Interpolación — `act09_interpolacion`

Entre A = (−60, 20, −20, 20, 0) y B = (60, −20, 40, −30, 20) se ejecutaron interpolación lineal, cúbica y quíntica con $T = 6$ s (con 3 s se soltaba el cable de la base).

| Método | Vel. máx [°/s] | Acel. máx [°/s²] | Jerk RMS planeado [°/s³] |
|---|---|---|---|
| Lineal | 20.0 | 500.0 | 872 |
| Cúbica | 30.0 | 19.7 | 23 |
| Quíntica | 37.5 | 19.2 | 8 |

![Comparación de los tres métodos en la base](evidencias/act09/comparacion_metodos.png)

La lineal salta en velocidad al arrancar y frenar, la cúbica salta en aceleración y la quíntica no salta en ninguna, por eso es la más suave. El servo va unos 0,5 s detrás del comando.

| Lineal | Cúbica | Quíntica |
|---|---|---|
| ![](evidencias/act09/lineal_medido.png) | ![](evidencias/act09/cubica_medido.png) | ![](evidencias/act09/quintica_medido.png) |

### Actividad 10. Trayectoria senoidal — `act10_sinusoide`

Se aplicó $q(t)=A\sin(2\pi f t)$ a la muñeca con dos amplitudes y dos frecuencias, 3 ciclos cada una (la base no, por el cable). Se calcularon el error máximo y el RMSE entre deseado y medido.

| A [°] | f [Hz] | Error máx [°] | RMSE [°] | Error máx sin el retardo [°] | RMSE sin el retardo [°] |
|---|---|---|---|---|---|
| 10 | 0.2 | 6.73 | 3.95 | 1.75 | 0.57 |
| 10 | 0.5 | 15.21 | 9.50 | 3.08 | 1.10 |
| 25 | 0.2 | 18.16 | 10.83 | 3.31 | 1.08 |
| 25 | 0.5 | 45.53 | 26.24 | 25.21 | 6.46 |

El servo alcanza la amplitud completa pero va 0,5 s atrasado, por eso el error crece con A y f. Quitando ese retardo, el error baja a 1–3° salvo en la prueba más rápida.

| | f = 0.2 Hz | f = 0.5 Hz |
|---|---|---|
| A = 10° | ![](evidencias/act10/A10_f0.2.png) | ![](evidencias/act10/A10_f0.5.png) |
| A = 25° | ![](evidencias/act10/A25_f0.2.png) | ![](evidencias/act10/A25_f0.5.png) |

### Actividad 11. Cinemática directa — `act11_fk`

Se calculó la FK con la tabla DH (sección 7) para las cinco configuraciones de la Actividad 7:

| q [°] | x [mm] | y [mm] | z [mm] | roll [°] | pitch [°] | yaw [°] |
|---|---|---|---|---|---|---|
| 0, 0, 0, 0 | 0.0 | 0.0 | 451.0 | 0.0 | −90.0 | 0.0 |
| 25, 25, 20, −20 | 150.9 | 70.4 | 399.9 | 0.0 | −65.0 | 25.0 |
| −35, 35, −30, 30 | 110.8 | −77.6 | 410.8 | 0.0 | −55.0 | −35.0 |
| 85, −20, 55, 25 | 10.7 | 122.9 | 368.4 | 0.0 | −30.0 | 85.0 |
| 80, −35, 55, −45 | −12.7 | −72.1 | 415.0 | 180.0 | −65.0 | −100.0 |

Para validarla, se llevó el robot a cada configuración (`--robot`) y se comparó la FK, evaluada con las medidas del URDF del KIT, con la posición del `end_effector` que publica TF en RViz:

| q pedida [°] | q medida [°] | FK, medidas reales [mm] | FK, medidas KIT [mm] | TF en RViz [mm] | \|FK KIT − TF\| [mm] |
|---|---|---|---|---|---|
| 0, 0, 0, 0 | 0.3, 0.6, 0.3, −0.3 | (3.8, 0.0, 451.0) | (3.4, 0.0, 336.5) | (3.4, 0.0, 336.5) | 0.00 |
| 25, 25, 20, −20 | 24.2, 26.1, 20.5, −19.6 | (158.7, 71.3, 395.2) | (140.5, 63.1, 286.1) | (140.3, 63.5, 286.1) | 0.42 |
| −35, 35, −30, 30 | −34.6, 35.8, −29.3, 29.6 | (115.9, −80.0, 408.5) | (97.5, −67.3, 301.1) | (97.5, −67.3, 301.1) | 0.00 |
| 85, −20, 55, 25 | 84.8, −19.1, 56.0, 25.5 | (11.9, 129.7, 362.5) | (9.3, 100.9, 266.2) | (9.3, 100.9, 266.2) | 0.00 |
| 80, −35, 55, −45 | 80.1, −34.9, 55.4, −44.9 | (−12.3, −69.9, 415.3) | (−9.7, −55.6, 304.9) | (−9.7, −55.6, 304.9) | 0.00 |

Coinciden en menos de 0,5 mm, así que las ecuaciones están bien. La diferencia con las medidas reales es solo de dónde pone el URDF la base y la punta.

### Actividad 12. Cinemática inversa — `act12_ik`

Para cada punto $(x, y, z, \theta)$ se calcularon las cuatro soluciones (base al frente o girada, codo arriba o abajo), se descartaron las que salen de los límites y se ejecutó la más cercana a la pose actual. El TCP alcanzado se calculó con la FK sobre la posición medida.

| x, y, z [mm] | θ [°] | Soluciones válidas | Elegida q1..q4 [°] | TCP alcanzado [mm] | Error [mm] |
|---|---|---|---|---|---|
| 200, 0, 250 | 0 | 1 de 4 | 0.0, −9.4, 88.7, 10.8 | 203.4, 0.0, 242.1 | 8.6 |
| 180, 100, 200 | 30 | 1 de 4 | 29.1, 3.0, 72.7, 44.3 | 180.4, 98.9, 192.5 | 7.6 |
| 150, −120, 180 | 45 | 2 de 4 | −38.7, 6.1, 67.2, 61.7 | 150.1, −119.1, 173.0 | 7.1 |
| 220, 0, 150 | 60 | 1 de 4 | 0.0, 39.9, 26.2, 83.9 | 219.8, −1.1, 143.1 | 7.0 |
| 0, 200, 220 | 30 | 2 de 4 | 90.0, 3.8, 60.1, 56.1 | 2.0, 202.8, 208.9 | 11.7 |
| 160, 0, 120 | 90 | 0 de 4 | Ninguna: pide $q_4 = 101.4°$ y el límite es 90°. | — | — |
| 400, 0, 200 | 0 | — | Fuera de alcance. No se mueve. | — | — |

El error es de 7 a 12 mm, casi todo en $z$: con el brazo extendido el peso lo baja por el juego de los servos.

### Actividad 13. Enseñanza y repetición — `act13_ensenanza`

Con la versión web `act13_web` (http://localhost:8092) se movió el robot con sliders, se guardaron 9 poses con nombre en [`poses.yaml`](evidencias/act13/poses.yaml) y se reprodujeron en orden con 2 s de transición. También se pueden borrar, cambiar el tiempo y detener la reproducción.

| # | Nombre | Base | Hombro | Codo | Muñeca | Pinza |
|---|---|---|---|---|---|---|
| 1 | base | 0 | 0 | 0 | 0 | 0 |
| 2 | pose 1 | 45 | 0 | 0 | 0 | 0 |
| 3 | pose 2 | 45 | 30 | 0 | 0 | 0 |
| 4 | pose 3 | 0 | 0 | 40 | 0 | 0 |
| 5 | pose 4 | 0 | 0 | 0 | 40 | 0 |
| 6 | pose 5 | 0 | 0 | 0 | 40 | 59 |
| 7 | pose 6 | 0 | 0 | 49 | 40 | 59 |
| 8 | pose 7 | 76 | 12 | 49 | 40 | 59 |
| 9 | pose 8 | −37 | −17 | −48 | −25 | −139 |

### Actividad 14. Trazado de una figura — `act14_trazado`

Se definió un cuadrado de 60 mm centrado en (180, 0) mm a 150 mm de altura, con la pinza inclinada 60°. Se dividió en puntos cada 2 mm (141 en total), se resolvió la IK de todos antes de mover y se recorrió a 10 mm/s. El trazado es virtual: el programa publica en `/lab5/trazo` el plan (gris) y el recorrido medido (rojo), y RViz los dibuja.

![Trazado del cuadrado: plan y recorrido medido](evidencias/act14/trazado.png)

Error máximo 15,0 mm y promedio 10,4 mm. Visto desde arriba la figura sale casi exacta; el error es en $z$, por la misma caída de la Actividad 12. Datos: [`trazado.csv`](evidencias/act14/trazado.csv).

### Actividad 15. Coreografía — `act15_coreografia`

Se eligió **"Pedro"** (Raffaella Carrà, remix de Jaxomy y Agatino Romero). Con `librosa` se midió el tempo (152 BPM, un compás cada 1,58 s) y dónde empieza el drop (42,2 s). Se escribieron 30 keyframes en [`coreografia.yaml`](evidencias/act15/coreografia.yaml): en la intro un cambio cada dos compases, en el drop uno por compás. Entre keyframes se usa interpolación quíntica. El programa valida que empiece y termine en la pose segura, dure más de 45 s y mueva cada articulación más de 10°; luego arranca la canción y el robot a la vez.

La ejecución duró 67,8 s sin intervención. El giro de la base en el drop se limitó a ±20° por el cable.

| Plan | Deseado contra medido |
|---|---|
| ![](evidencias/act15/coreografia_plan.png) | ![](evidencias/act15/coreografia.png) |

## 7. Cinemática directa

### Parámetros Denavit-Hartenberg (convención estándar)

| $i$ | $\theta_i$ | $d_i$ [mm] | $a_i$ [mm] | $\alpha_i$ |
|---|---|---:|---:|---|
| 1 | $q_1$ | 127.00 | 0 | −90° |
| 2 | $q_2-90°$ | 0 | 105.00 | 0 |
| 3 | $q_3$ | 0 | 104.00 | 0 |
| 4 | $q_4$ | 0 | 115.00 | 0 |

con las medidas reales de la Actividad 3: $d_1 = 80 + 47 = 127$ mm (mesa→plato giratorio→eje del hombro), $L_2 = 105$, $L_3 = 104$ y $L_4 = 115$ mm hasta la punta de la pinza. El brazo del PhantomX Pincher es recto: en $q=0$, que es el cero absoluto de los AX-12A (raw 512), queda vertical. El desfase de $-90°$ en $\theta_2$ lleva $x_1$, horizontal, a la dirección del brazo. $q_2$, $q_3$ y $q_4$ positivos inclinan el brazo hacia $+X$ (hacia adelante), y $q_1$ positivo gira la base de $+X$ hacia $+Y$. Son los mismos sentidos del modelo del KIT y del robot (Actividad 2).

$$^{i-1}T_i=\begin{bmatrix}\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i\\ \sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i\\ 0 & \sin\alpha_i & \cos\alpha_i & d_i\\ 0&0&0&1\end{bmatrix},\qquad {}^0T_{TCP}={}^0T_1\,{}^1T_2\,{}^2T_3\,{}^3T_4\,T_{\text{herr}}$$

$T_{\text{herr}}$ es una rotación fija que deja el frame de la pinza con $x$ en la dirección de aproximación. Con ese frame, $\text{roll}=0$, $\text{pitch}=\theta$ (inclinación de la pinza respecto a la horizontal, positiva hacia abajo) y $\text{yaw}=q_1$, lo que hace fácil leer la orientación. En $q=0$ la pinza apunta hacia arriba: $\theta=-90°$. Los ángulos se extraen con la convención ZYX de URDF y RViz.

### Forma cerrada (la misma respuesta, más fácil de interpretar)

Cada ángulo acumulado se mide desde la vertical:

$$r=L_2\sin q_2+L_3\sin(q_2+q_3)+L_4\sin(q_2+q_3+q_4)$$
$$z=d_1+L_2\cos q_2+L_3\cos(q_2+q_3)+L_4\cos(q_2+q_3+q_4)$$
$$x=r\cos q_1,\qquad y=r\sin q_1,\qquad \theta=q_2+q_3+q_4-90°$$

### Validación

- Con las medidas del KIT, la cadena DH se comparó con la cadena de transformaciones del URDF `phantomx_pincher.urdf` en 2000 configuraciones al azar. La posición del `end_effector` coincide hasta el redondeo numérico ($3\times10^{-13}$ mm).
- `act11_fk --robot` compara en línea con TF, la posición que dibuja RViz (Actividad 11).

## 8. Cinemática inversa

Entrada: $(x, y, z, \theta)$, con $\theta$ la inclinación de la pinza respecto a la horizontal, positiva hacia abajo.

1. **Base.** $q_1=\operatorname{atan2}(y,x)$ y $r=\sqrt{x^2+y^2}$; $\theta$ se mide en el plano vertical que contiene el punto, mirando hacia él. Hay una segunda familia con la base girada 180°: $q_1+\pi$, $r\to -r$ y $\theta\to\pi-\theta$, con el brazo inclinado hacia atrás.
2. **Muñeca.** Se retrocede el largo de la herramienta en la dirección de la pinza:
   $$w_r=r-L_4\cos\theta,\qquad w_z=z+L_4\sin\theta,\qquad u=w_r,\; v=w_z-d_1$$
3. **Brazo de dos eslabones** ($\ell_2$, $L_3$) hasta la muñeca:
   $$\cos\delta=\frac{u^2+v^2-\ell_2^2-L_3^2}{2\,\ell_2 L_3}$$
   Si $|\cos\delta|>1$, el punto **no es alcanzable** y se informa. Las dos soluciones $\delta=\pm\arccos(\cdot)$ son codo arriba y codo abajo:
   $$\alpha=\operatorname{atan2}(v,u)-\operatorname{atan2}(L_3\sin\delta,\;\ell_2+L_3\cos\delta)$$
   $$q_2=90°-\alpha,\qquad q_3=-\delta,\qquad q_4=\theta+90°-q_2-q_3$$

   donde $\alpha$ es el ángulo del brazo superior sobre la horizontal y $\alpha+\delta$ el del antebrazo.
   El codo se clasifica como "arriba" si queda a la izquierda del vector hombro→muñeca.
4. **Filtro y elección.** De hasta cuatro soluciones se descartan las que violan `limites.yaml`. Se ejecuta la válida que minimiza $\sum_i|q_i-q_i^{\text{actual}}|$.
5. **Verificación.** Cada solución se pasa por la cinemática directa. En una prueba con 3000 configuraciones al azar en $[-86°, 86°]^4$, la IK recuperó todas, con un error articular menor a $4\times10^{-12}$ rad.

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

Ubuntu 26.04 LTS, ROS 2 Lyrical Luth Desktop, `python3-numpy`, `python3-matplotlib`, `python3-yaml` y `ffmpeg` (para el audio de la coreografía).

El repositorio solo contiene el paquete propio `lab5_pincher`. Los otros tres paquetes del workspace son de terceros y se copian a `Lab5_PhantomX_codigo_base/src/` desde su origen:

| Paquete | Origen | Uso |
|---|---|---|
| `pincher_control` | Repositorio base del curso (`phantom_ws/src`) | Controlador DYNAMIXEL (`control_servo`) y GUI de sliders |
| `pincher_description` | Repositorio base del curso | Dependencia del launch de `pincher_control` |
| `phantomx_pincher_description` | [KIT_Phantom_X_Pincher_ROS2](https://github.com/labsir-un/KIT_Phantom_X_Pincher_ROS2) (`phantom_ws/src`, mallas con Git LFS) | Modelo del robot real que se ve en RViz |

En `pincher_control/pincher_gui.py` el rango del slider de la pinza se amplió de ±90° a ±150° (`JOINT_LIMITS_DEG['gripper']`), porque la pinza se cierra hasta ±150° (Actividad 6).

### Compilación

```bash
source /opt/ros/lyrical/setup.bash
cd Lab5_PhantomX_codigo_base
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

`-DPython3_EXECUTABLE` fuerza el Python del sistema, que es el que tiene `catkin_pkg`. Sin esa opción, si hay otro `python3` en el `PATH`, CMake puede tomar ese.

### Ejecución

Terminal 1, el sistema completo: controlador con el robot real, puente de nombres `kit_joint_states`, `robot_state_publisher` con el modelo del KIT y RViz (con el display del trazo de la Actividad 14). Con `start_gui:=true` abre también la GUI de sliders:

```bash
ros2 launch lab5_pincher sistema_kit.launch.py
```

Terminal 2, la actividad:

| Actividad | Comando |
|---|---|
| 2 | `ros2 run lab5_pincher act02_identificar` |
| 4 | `ros2 run lab5_pincher act04_individual` · `--auto` |
| 5 | `ros2 run lab5_pincher act05_calibracion` · `--guardar` · `--verificar` |
| 6 | `ros2 run lab5_pincher act06_limites --margen 5` · web: `act06_web` (http://localhost:8091) |
| 7 | `ros2 run lab5_pincher act07_simultaneo --T 3` |
| 8 | `ros2 run lab5_pincher act08_secuencial --config 2` |
| 9 | `ros2 run lab5_pincher act09_interpolacion --A "-60 20 -20 20 0" --B "60 -20 40 -30 20" --T 6` |
| 10 | `ros2 run lab5_pincher act10_sinusoide --articulacion 4 --amplitudes 10 25 --frecuencias 0.2 0.5` |
| 11 | `ros2 run lab5_pincher act11_fk --tabla --robot` |
| 12 | `ros2 run lab5_pincher act12_ik` · `--prueba` |
| 13 | `ros2 run lab5_pincher act13_ensenanza` · web: `act13_web` (http://localhost:8092) |
| 14 | `ros2 run lab5_pincher act14_trazado` (cuadrado por defecto) · `--figura iniciales --texto AB` |
| 15 | `ros2 run lab5_pincher act15_coreografia --prueba` · sin opciones para ejecutar |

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

![Plano de planta del puesto](evidencias/plano/plano_planta.png)

Vista superior en el frame de la base ($x_0$ hacia adelante, $y_0$ a la izquierda; origen en el eje de la base). Las huellas de la placa del KIT, las cuatro canecas, la zona de recolección, la bomba y las manijas salen del URDF `phantomx_pincher.urdf`. El círculo azul es el alcance máximo con el brazo horizontal ($L_2+L_3+L_4 = 324$ mm, medidas reales). La zona roja es la que la base no alcanza por su límite seguro de ±145° (Actividad 6). El cuadrado verde es la zona de trazado de la Actividad 14 (60 × 60 mm centrado en $x = 180$ mm, a 150 mm sobre la mesa). Se regenera con `python3 evidencias/plano/plano_planta.py`.

## 13. Videos

Todos los videos empiezan con la introducción oficial del laboratorio LabSIR.

Los videos están en YouTube; aquí solo van los enlaces. Para cada uno, reemplaza `ID` por el identificador del video (lo que va después de `youtu.be/`): la miniatura enlaza al video.

| Actividad | Video |
|---|---|
| 4. Movimiento individual | [![Act. 4](https://img.youtube.com/vi/ID/0.jpg)](https://youtu.be/ID) |
| 7. Movimiento simultáneo | [![Act. 7](https://img.youtube.com/vi/ID/0.jpg)](https://youtu.be/ID) |
| 8. Movimiento secuencial | [![Act. 8](https://img.youtube.com/vi/ID/0.jpg)](https://youtu.be/ID) |
| 13. Enseñanza y repetición de poses | [![Act. 13](https://img.youtube.com/vi/ID/0.jpg)](https://youtu.be/ID) |
| 14. Trazado de la figura | [![Act. 14](https://img.youtube.com/vi/ID/0.jpg)](https://youtu.be/ID) |
| 15. Coreografía completa | [![Act. 15](https://img.youtube.com/vi/ID/0.jpg)](https://youtu.be/ID) |

## 14. Lista de entregables

- [x] Descripción de la solución planteada (secciones 1 a 4)
- [x] Diagrama de flujo de las acciones del robot (sección 5)
- [x] Código fuente (`src/lab5_pincher`)
- [x] Plano de planta (sección 12)
- [x] Desarrollo de la cinemática directa e inversa (secciones 7 y 8)
- [x] Gráficas de calibración, interpolación y trayectoria senoidal con el robot real (Actividades 5, 9 y 10)
- [ ] Video de movimientos, enseñanza y trazado (sección 13)
- [ ] Video completo de la coreografía (sección 13)
- [x] Conclusiones (sección 15)
- [x] Sin carpetas `build`, `install` ni `log` (`.gitignore`)

## 15. Conclusiones

- Se identificaron los cinco motores (IDs 1 a 5) y su articulación, y se comprobó que cada uno se mueve en ambos sentidos desde la referencia.
- Se determinaron experimentalmente los límites físicos de cada articulación, y desde entonces todos los programas rechazan comandos fuera de ellos.
- Se estableció la comunicación entre ROS 2 y los servos DYNAMIXEL, y se logró que RViz mostrara el robot en la misma posición que el robot real, una vez que se cambió el modelo del curso por el del KIT.
- Se logró el seguimiento de trayectorias articulares y cartesianas. La interpolación quíntica fue la más suave (jerk RMS planeado de 8 °/s³, contra 23 de la cúbica y 872 de la lineal), porque lleva la velocidad y la aceleración a cero en los extremos.
- El sistema resultó sensible a los movimientos bruscos o rápidos: el cable entre la base y el hombro se desconectaba con los giros rápidos de la base, y había que reconectarlo y repetir la prueba. Con movimientos más lentos se completaron todas las actividades.
- ROS 2 permitió conectar y controlar el robot de forma relativamente sencilla: el controlador, la visualización y cada actividad corren como nodos independientes que se comunican por tópicos.
