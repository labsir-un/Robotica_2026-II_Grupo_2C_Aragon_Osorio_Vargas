<div align="center">

<picture>
    <source srcset="https://imgur.com/5bYAzsb.png" media="(prefers-color-scheme: dark)">
    <source srcset="https://imgur.com/Os03JoE.png" media="(prefers-color-scheme: light)">
    <img src="https://imgur.com/Os03JoE.png" alt="Escudo UNAL" width="300px">
</picture>

<h3>Curso de Robótica 2026-II · Grupo 2C</h3>

<h1>Laboratorio No. 04<br>Robótica de Desarrollo — Intro a ROS 2 Lyrical Luth y Turtlesim</h1>

<h3>Control por teclado, trayectorias automáticas, letras y sistema líder-seguidor en Python (<code>rclpy</code>)</h3>

<h4>Jesús Aragón · Felipe Osorio · Jhon Vargas</h4>

<p>
  <img alt="Ubuntu 26.04 LTS" src="https://img.shields.io/badge/Ubuntu-26.04%20LTS-E95420?logo=ubuntu&logoColor=white">
  <img alt="ROS 2 Lyrical" src="https://img.shields.io/badge/ROS%202-Lyrical%20Luth-22314E?logo=ros&logoColor=white">
  <img alt="Python" src="https://img.shields.io/badge/Python-rclpy-3776AB?logo=python&logoColor=white">
</p>

</div>

---

## Video de la práctica

<div align="center">

[![Laboratorio 04 — ROS 2 Lyrical y Turtlesim](https://i.ytimg.com/vi/1358gZKJF4o/hqdefault.jpg)](https://youtu.be/1358gZKJF4o)

**[Laboratorio 04 — ROS 2 Lyrical y Turtlesim](https://youtu.be/1358gZKJF4o)**

*Control por teclado, figuras, letras y sistema líder-seguidor en turtlesim*

</div>

---

## Contenido

| Carpeta | Contenido |
|---|---|
| [`codigo/`](./codigo) | Paquete ROS 2 `my_turtle_controller` (`move_turtle.py`, `follow_turtle.py`, `setup.py`, `package.xml`) |
| [`evidencias/`](./evidencias) | Capturas de ejecución (`manual.png`, `figuras.png`, `letras.png`, `lider_seguidor.png`, `rqt_graph.png`) y salidas de consola (`ros2_info.txt`) |

---

## 1. Descripción general del laboratorio

En este laboratorio se implementa el control de tortugas en el simulador `turtlesim` mediante nodos propios en Python usando `rclpy`, sin depender de `turtle_teleop_key`. El proyecto incluye teleoperación por teclado, trayectorias geométricas automáticas, navegación autónoma con evitación de paredes, dibujo de letras personalizadas, uso de servicios de `turtlesim` y un sistema líder-seguidor entre dos tortugas (`turtle1` y `turtle2`).

### Cómo compilar y ejecutar

```bash
colcon build --packages-select my_turtle_controller
source install/setup.bash
```

En tres terminales distintas:
```bash
# Terminal 1: simulador
ros2 run turtlesim turtlesim_node

# Terminal 2: control de turtle1
ros2 run my_turtle_controller move_turtle

# Terminal 3: seguidor turtle2
ros2 run my_turtle_controller follow_turtle
```

---

## 2. Control manual (`move_turtle.py`)

El nodo configura la terminal en modo `cbreak` (`tty` + `termios`) y lee teclas sin bloquear el nodo usando `select.select` dentro de un único timer periódico (`0.05 s`, 20 Hz). Al detectar una flecha, desactiva el modo automático y publica un mensaje `geometry_msgs/msg/Twist` en `/turtle1/cmd_vel`:

| Tecla | Acción | Velocidad publicada |
|---|---|---|
| `↑` | Avanzar hacia adelante | `linear.x = +1.0` |
| `↓` | Retroceder | `linear.x = -1.0` |
| `←` | Girar a la izquierda | `angular.z = +1.0` |
| `→` | Girar a la derecha | `angular.z = -1.0` |

---

## 3. Funciones automáticas y servicios

Todas las acciones se ejecutan de forma no bloqueante usando una cola de pasos (`self.pasos`) o banderas de estado evaluadas en el timer de `0.05 s`:

- **`S` (Cuadrado):** llama a `generarForma('cuadrado', 2)` encolando 4 segmentos de avance (`2.0` unidades) alternados con 4 giros de `90°`.
- **`T` (Triángulo equilátero):** llama a `generarForma('triangulo', 2)` encolando 3 segmentos de avance alternados con 3 giros de `120°`.
- **`R` (Reiniciar):** detiene la tortuga y llama de forma asíncrona al servicio `/reset` (`std_srvs/srv/Empty`).
- **`P` (Lápiz):** alterna el estado `self.lapiz_apagado` llamando al servicio `/turtle1/set_pen` (`turtlesim_msgs/srv/SetPen`).
- **`A` (Modo automático):** activa o desactiva `navegar_auto()`. En zona libre cambia la velocidad angular aleatoria (`random.uniform(-2.5, 2.5)`) cada `1.0 s` (20 ticks). Si `/turtle1/pose` se acerca a menos de `1.2` unidades de cualquier borde (`0` a `11.08`), calcula el ángulo hacia el centro `(5.54, 5.54)` y gira hacia adentro para evitar chocar o salir de la ventana.
- **`Q` (Detener):** llama a `detener()`, limpia la cola de pasos, apaga el modo automático y publica velocidades en `0.0`.

---

## 4. Dibujo de letras personalizadas

Se implementaron los métodos auxiliares `avanzar(dist)` y `girar(grados)` que convierten distancias y ángulos en ticks de `0.05 s` dentro de `self.pasos`. Con ellos se construyeron las secuencias para las iniciales de los integrantes (Jesús Aragón, Felipe Osorio y Jhon Vargas). La `A` de Aragón no se incluye porque esa tecla está reservada para el modo automático.

- **`J`:** `dibujar_J()` (Jesús y Jhon)
- **`F`:** `dibujar_F()` (Felipe)
- **`O`:** `dibujar_O()` (Osorio)
- **`V`:** `dibujar_V()` (Vargas)

### Tiempo y número de ticks

Cada paso de `self.pasos` es `[vx, vy, wz, ticks]`. En cada tick del timer (`Δt = 0.05 s`) se publica esa velocidad en `/turtle1/cmd_vel` y se descuenta un tick; al llegar a cero se pasa al siguiente paso. Como `distancia = velocidad × tiempo`:

- **`avanzar(dist)`:** con `v = 1.0`, `ticks = dist / (v · Δt)`. Por ejemplo, `avanzar(2.0)` son 40 ticks (2 s).
- **`girar(grados)`:** usa siempre 20 ticks (1 s) y despeja la velocidad angular: `w = rad(grados) / (Δt · 20)`. Por ejemplo, `girar(90)` gira a `π/2 rad/s` durante 1 s.

### Trazos de cada letra

Cada letra es una secuencia de `girar` y `avanzar`:

| Letra | Secuencia |
|---|---|
| `J` | trazo corto 0.5 hacia arriba y de regreso → base 0.8 → sube 2.0 → barra superior (0.5 a la izquierda y 1.0 a la derecha) |
| `F` | sube 2.0 → brazo superior 1.2 → regresa 1.2 → baja 1.0 → brazo del medio 0.9 |
| `O` | rectángulo de 1.2 × 2.0 (avanza y gira 90° cuatro veces) |
| `V` | diagonal 2.13 a 70° → regresa al vértice → segunda diagonal 2.13 a 110° (giro −140°) |

---

## 5. Sistema líder-seguidor (`follow_turtle.py`)

El nodo `follow_turtle` implementa el seguimiento de `turtle2` hacia `turtle1`:

1. Al iniciar, espera el servicio `/spawn` (`turtlesim_msgs/srv/Spawn`) y crea a `turtle2` en `(2.0, 2.0)`.
2. Se suscribe a `/turtle1/pose` y `/turtle2/pose` (`turtlesim_msgs/msg/Pose`).
3. En un timer de `0.05 s`, calcula la distancia euclidiana `dist = hypot(dx, dy)` y el error angular relativo normalizado entre `atan2(dy, dx)` y `pose2.theta`.
4. Si `dist > 0.5`, publica en `/turtle2/cmd_vel` una velocidad lineal proporcional (`min(1.5 * dist, 2.0)`) y angular proporcional (`4.0 * err_ang`) para aproximarse progresivamente sin colisionar.

En resumen: `turtle2` gira hacia donde está `turtle1` y avanza más rápido mientras más lejos esté; al quedar a 0.5 unidades se detiene.

---

## 6. Nodos, tópicos y servicios utilizados

- **Nodos:**
  - `/turtlesim`: simulador gráfico.
  - `/move_turtle`: control manual, automático, figuras y letras de `turtle1`.
  - `/follow_turtle`: control seguidor de `turtle2`.
- **Tópicos:**
  - `/turtle1/cmd_vel` (`geometry_msgs/msg/Twist`): comandos de velocidad de `turtle1`.
  - `/turtle1/pose` (`turtlesim_msgs/msg/Pose`): posición y orientación de `turtle1`.
  - `/turtle2/cmd_vel` (`geometry_msgs/msg/Twist`): comandos de velocidad de `turtle2`.
  - `/turtle2/pose` (`turtlesim_msgs/msg/Pose`): posición y orientación de `turtle2`.
- **Servicios:**
  - `/reset` (`std_srvs/srv/Empty`): reinicia la simulación.
  - `/turtle1/set_pen` (`turtlesim_msgs/srv/SetPen`): activa o desactiva el trazo del lápiz.
  - `/spawn` (`turtlesim_msgs/srv/Spawn`): crea a `turtle2` en el simulador.

---

## 7. Diagrama de flujo

```mermaid
flowchart TD
    A["Inicio del nodo move_turtle y follow_turtle"] --> B["Configurar terminal cbreak y crear timer 0.05s"]
    B --> C{"¿Hay tecla en stdin?"}
    C -- "Flechas" --> D["Desactivar auto y publicar Twist manual"]
    C -- "S / T" --> E["Encolar pasos de Cuadrado o Triángulo"]
    C -- "J / F / O / V" --> F["Encolar pasos de letra personalizada"]
    C -- "R / P" --> G["Llamar servicio /reset o /turtle1/set_pen"]
    C -- "A" --> H["Alternar modo_auto"]
    C -- "Q" --> I["detener(): limpiar pasos y Twist = 0"]
    C -- "No" --> J{"¿modo_auto activo?"}
    J -- "Sí" --> K{"¿Cerca de pared?"}
    K -- "Sí" --> L["Girar hacia el centro (5.54, 5.54)"]
    K -- "No" --> M["Cambiar vel angular aleatoria cada 1s"]
    J -- "No" --> N{"¿Hay pasos en cola?"}
    N -- "Sí" --> O["Ejecutar siguiente tick de self.pasos"]
    N -- "No" --> I
    D --> P["Publicar en /turtle1/cmd_vel"]
    E --> P
    F --> P
    L --> P
    M --> P
    O --> P
    I --> P

    Q["follow_turtle: leer /turtle1/pose y /turtle2/pose"] --> R["Calcular distancia y error angular"]
    R --> S["Publicar en /turtle2/cmd_vel"]

    P --> T{"¿Ctrl+C / KeyboardInterrupt?"}
    T -- "No" --> C
    T -- "Sí" --> U["Restaurar terminal (termios) y rclpy.shutdown()"]
```

---

## 8. Verificación de la arquitectura ROS 2

### `ros2 node list`
Permite ver todos los nodos activos en el grafo de ROS 2 (`/turtlesim`, `/move_turtle`, `/follow_turtle`), confirmando que cada componente corre como un proceso independiente.
```text
/follow_turtle
/move_turtle
/turtlesim
```

### `ros2 topic list`
Lista todos los canales de comunicación por publicación/suscripción activos, verificando la existencia de `/turtle1/cmd_vel`, `/turtle1/pose`, `/turtle2/cmd_vel` y `/turtle2/pose`.
```text
/parameter_events
/rosout
/turtle1/cmd_vel
/turtle1/color_sensor
/turtle1/pose
/turtle2/cmd_vel
/turtle2/color_sensor
/turtle2/pose
```

### `ros2 topic echo /turtle1/pose`
Muestra en tiempo real los mensajes `Pose` (`x`, `y`, `theta`, velocidades) que publica `turtlesim` y que consumen tanto `move_turtle` (evitación de paredes) como `follow_turtle` (seguimiento).
```text
x: 7.596412658691406
y: 9.89030933380127
theta: -0.15128734707832336
linear_velocity: 0.0
angular_velocity: -3.0
---
```

### `ros2 topic info /turtle1/cmd_vel`
Muestra el tipo de mensaje (`geometry_msgs/msg/Twist`) y el número de publicadores y suscriptores conectados al tópico de velocidad de `turtle1`.
```text
Type: geometry_msgs/msg/Twist
Publisher count: 1
Subscription count: 2
```

### `ros2 service list`
Lista los servicios disponibles en la red ROS 2, incluyendo `/reset`, `/turtle1/set_pen` y `/spawn` utilizados por nuestros nodos.
```text
/clear
/follow_turtle/describe_parameters
/follow_turtle/get_parameter_types
/follow_turtle/get_parameters
/follow_turtle/get_type_description
/follow_turtle/list_parameters
/follow_turtle/set_parameters
/follow_turtle/set_parameters_atomically
/kill
/move_turtle/describe_parameters
/move_turtle/get_parameter_types
/move_turtle/get_parameters
/move_turtle/get_type_description
/move_turtle/list_parameters
/move_turtle/set_parameters
/move_turtle/set_parameters_atomically
/reset
/spawn
/turtle1/set_pen
/turtle1/teleport_absolute
/turtle1/teleport_relative
/turtle2/set_pen
/turtle2/teleport_absolute
/turtle2/teleport_relative
/turtlesim/describe_parameters
/turtlesim/get_parameter_types
/turtlesim/get_parameters
/turtlesim/get_type_description
/turtlesim/list_parameters
/turtlesim/set_parameters
/turtlesim/set_parameters_atomically
```

### `ros2 run rqt_graph rqt_graph`
Representa gráficamente la arquitectura completa: los nodos como elipses y los tópicos como cajas conectando a `/move_turtle`, `/turtlesim` y `/follow_turtle`.

![rqt_graph](./evidencias/rqt_graph.png)

---

## 9. Evidencias de funcionamiento

### Movimiento manual
![Movimiento manual](./evidencias/manual.png)

### Dibujo de figuras geométricas (`S` y `T`)
![Figuras geométricas](./evidencias/figuras.png)

### Dibujo de letras personalizadas (`J`, `F`, `O`, `V`)
![Letras personalizadas](./evidencias/letras.png)

### Sistema líder-seguidor (`turtle1` y `turtle2`)
![Sistema líder-seguidor](./evidencias/lider_seguidor.png)

---

## 10. Video de respaldo

<div align="center">

[![Control de tortugas con ROS 2 Lyrical | Turtlesim](https://i.ytimg.com/vi/4rXLI_9ybDQ/hqdefault.jpg)](https://youtu.be/4rXLI_9ybDQ)

**[Control de tortugas con ROS 2 Lyrical | Turtlesim](https://youtu.be/4rXLI_9ybDQ)**

*Copia del video de la práctica, por si el enlace principal no está disponible*

</div>
