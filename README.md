# Drone Simulation

Simulación de un cuadricóptero X500 con cámara de profundidad usando **ROS 2 Jazzy**, **Gazebo** y **PX4 SITL**. El dron despega y vuela a puntos objetivo en modo offboard, mientras OctoMap construye un mapa 3D del entorno a partir de la nube de puntos de la cámara.

| Componente | Estado |
|---|---|
| Simulación en Gazebo (mundo vacío y con paredes) | Disponible |
| Control offboard a un punto objetivo | Disponible |
| TF de la pose de PX4 y mapeo con OctoMap | Disponible |
| Planificación de trayectorias (A* en grilla 3D) | En desarrollo |

> El dron vuela en línea recta hacia el objetivo: **todavía no evita obstáculos**.

## Arquitectura

```
 Gazebo ──── sensores / motores ──── PX4 SITL
   │                                    │
   │ /depth_camera/points, /clock       │ uXRCE-DDS (UDP 8888)
   ▼                                    ▼
 ros_gz_bridge                    MicroXRCEAgent
   │                                    │ /fmu/out/*          ▲ /fmu/in/*
   ▼                                    ▼                     │
 octomap_server ◄── TF map→base_link ── px4_tf_broadcaster    goto_position ◄── /goal_point
```

Árbol de TF: `map` → `base_link` (dinámica, desde PX4) → `camera_link` (estática).

## Paquetes

| Paquete (`src/`) | Contenido |
|---|---|
| `drone_description` | Modelos (`x500_base`, `x500`, `OakD-Lite`, `x500_depth`), mundos y archivos launch |
| `drone_interface` | Nodo `px4_tf_broadcaster`: convierte la pose de PX4 (NED/FRD) a ROS (ENU/FLU) y publica la TF |
| `drone_control` | Nodo `goto_position`: activa el modo offboard, arma el dron y lo lleva al objetivo |
| `drone_planning` | `GridMap`, base del planificador A*. Incompleto: aún no se compila ni genera nodos |
| `px4_msgs` | Mensajes de PX4, clonados de [PX4/px4_msgs](https://github.com/PX4/px4_msgs) |

## Requisitos

- Ubuntu 24.04 y [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html)
- [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot), con una versión compatible con la de `px4_msgs`
- [Micro XRCE-DDS Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent) (v2.4.3)
- [QGroundControl](https://qgroundcontrol.com/) (opcional, ver [Armado](#armado-sin-qgroundcontrol))

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-octomap-server ros-jazzy-eigen3-cmake-module
```

Los comandos siguientes suponen que PX4 está en `~/PX4-Autopilot`. Para compilarlo:

```bash
cd ~/PX4-Autopilot
make px4_sitl_default
```

## Compilación

Desde la raíz del workspace:

```bash
# Solo si falta src/px4_msgs
git clone -b main https://github.com/PX4/px4_msgs.git src/px4_msgs

source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

La primera compilación de `px4_msgs` puede tardar varios minutos.

> No uses `-DBUILD_TESTING=OFF`: `drone_interface` y `drone_description` definen sus reglas de instalación dentro de `if(BUILD_TESTING)`, así que no instalarían el nodo, los modelos, los mundos ni los launch.

## Ejecución

Usa una terminal por paso, en este orden. En las de ROS 2 (1, 4 y 5), carga antes `source install/setup.bash` desde la raíz del workspace.

**1. Simulación, bridge, TF y OctoMap**

```bash
ros2 launch drone_description walls_world.launch.py   # o empty_world.launch.py
```

**2. Agente DDS**

```bash
MicroXRCEAgent udp4 -p 8888
```

**3. PX4 SITL**, conectado al dron que ya existe en el mundo

```bash
source /opt/ros/jazzy/setup.bash   # para que PX4 encuentre `gz`
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4002 PX4_GZ_MODEL_NAME=x500_depth_0 ./build/px4_sitl_default/bin/px4
```

### Armado sin QGroundControl

PX4 rechaza el armado si no hay una estación de tierra conectada (`Preflight Fail: No connection to the GCS`). Abre QGroundControl o, **solo en simulación**, ejecuta esto en la consola `pxh>` de PX4:

```
param set NAV_DLL_ACT 0
```

**4. Control**, cuando PX4 muestre `Ready for takeoff!`

```bash
ros2 run drone_control goto_position
```

El dron se arma y sube a 2.5 m. El nodo envía la orden de armado una sola vez, aproximadamente 1 s después de iniciar; si PX4 la rechaza, corrige la causa y reinicia el nodo.

**5. Enviar un objetivo**

```bash
ros2 topic pub --once /goal_point geometry_msgs/msg/Point "{x: 3.0, y: 0.0, z: 3.0}"
```

### Coordenadas de `/goal_point`

Son metros respecto al origen local de PX4, con **x = norte, y = este, z = altura** (positiva hacia arriba). Gazebo y el frame `map` usan x = este, y = norte, por lo que **x e y están intercambiados**:

| `/goal_point` | Posición en Gazebo / `map` |
|---|---|
| `{x: 3, y: 0, z: 3}` | `(0, 3, 3)` |
| `{x: 0, y: 3, z: 3}` | `(3, 0, 3)` |

En `walls_world` hay paredes de 15 m de alto cerca del origen: una en `y = 5` y otra en `x = 5` (coordenadas de Gazebo). Por ejemplo, `{x: 5, y: 0, z: 3}` lleva al dron contra la primera.

### Visualizar el mapa

```bash
rviz2 --ros-args -p use_sim_time:=true
```

Elige `map` como *Fixed Frame* y añade `TF`, `/occupied_cells_vis_array` (MarkerArray) y `/depth_camera/points` (PointCloud2).

## Tópicos principales

| Tópico | Tipo | Uso |
|---|---|---|
| `/goal_point` | `geometry_msgs/Point` | Objetivo de `goto_position` |
| `/fmu/in/offboard_control_mode` | `px4_msgs/OffboardControlMode` | Señal offboard, a 10 Hz |
| `/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | Consigna de posición (NED), a 10 Hz |
| `/fmu/in/vehicle_command_v1` | `px4_msgs/VehicleCommand` | Modo offboard y armado |
| `/fmu/out/vehicle_local_position_v1` | `px4_msgs/VehicleLocalPosition` | Posición estimada (NED) |
| `/fmu/out/vehicle_attitude` | `px4_msgs/VehicleAttitude` | Orientación estimada |
| `/depth_camera/points` | `sensor_msgs/PointCloud2` | Entrada de OctoMap |

OctoMap usa una resolución de 0.15 m y un alcance máximo de 8 m, configurables en `src/drone_description/launch/`.

## Solución de problemas

| Síntoma | Causa probable |
|---|---|
| `Arming denied` | Falta la estación de tierra; ver [Armado](#armado-sin-qgroundcontrol) |
| No aparecen tópicos `/fmu/*` | El agente no está activo, o `ROS_DOMAIN_ID` difiere entre terminales |
| Aparecen `/fmu/*` pero no llegan datos | Versiones distintas de PX4 y `px4_msgs`. El sufijo `_v1` depende de la versión del mensaje: compáralo con `ros2 topic list` |
| PX4 no encuentra el modelo | Gazebo debe estar abierto antes de iniciar PX4 |
| OctoMap no genera mapa | Falta la TF `map` → `base_link`, que solo se publica con PX4 y el agente activos |

## Próximos pasos

- Completar `GridMap::lineFree` y la búsqueda A* en `drone_planning`
- Conectar el planificador con OctoMap y `goto_position` para evitar obstáculos

## Licencias

`drone_description` usa Apache-2.0; los modelos de [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models) y `px4_msgs` conservan sus propias licencias, incluidas en sus carpetas. Los demás paquetes aún no tienen licencia definida.
