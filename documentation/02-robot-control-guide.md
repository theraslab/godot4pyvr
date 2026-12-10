# Guía de navegación de `robot_control`

## Índice

- [Mapa de carpetas](#mapa-de-carpetas)
- [Responsabilidad de cada nivel](#responsabilidad-de-cada-nivel)
  - [Raíz de `robot_control`](#raíz-de-robot_control)
  - [`stras/`](#stras)
  - [`stras/input/`](#strasinput)
  - [`stras/simulation/`](#strassimulation)
  - [`stras/model/`](#strasmodel)
  - [`stras/geometry_output/`](#strasgeometry_output)
  - [`stras/visualization/`](#strasvisualization)
- [Recorrido de un cuadro](#recorrido-de-un-cuadro)
- [¿Dónde empiezo si quiero cambiar…?](#dónde-empiezo-si-quiero-cambiar)

Este documento sirve para ubicar rápidamente el código que conviene modificar al cambiar una parte importante del flujo de simulación STRAS/VR. Se describen las carpetas y los módulos de producción bajo `robot_control`; **la carpeta `tests/` queda fuera del alcance de esta guía**.

## Mapa de carpetas

```text
robot_control/
├── stras_vr_simulator.py
├── network_constants.py
├── network_constants.gd
└── stras/
    ├── geometry_output/
    ├── input/
    │   ├── helpers/
    │   ├── mapping_and_limits/
    │   └── transport_and_validation/
    ├── model/
    ├── simulation/
    └── visualization/
        ├── display/
        ├── mesh_rendering/
        └── network/
```

## Responsabilidad de cada nivel

### Raíz de `robot_control`

- [stras_vr_simulator.py](../robot_control/stras_vr_simulator.py): punto de entrada y orquestador del proceso Python. Recibe entradas, coordina mapeo, límites, estado virtual, cinemática y envío de geometría a Godot. También define opciones de ejecución como puertos, frecuencia máxima y modo de calibración. El flujo es de simulación/visualización; no envía comandos a hardware.
- [network_constants.py](../robot_control/network_constants.py) y [network_constants.gd](../robot_control/network_constants.gd): valores compartidos entre Python y Godot para hosts, puertos y versiones de protocolo. Mantener ambos archivos sincronizados cuando cambie el transporte.
- [__init__.py](../robot_control/__init__.py): marca la raíz como paquete Python.

### `stras/`

Agrupa la implementación del flujo STRAS: entrada, conversión a articulaciones, simulación virtual, cinemática, serialización y visualización Godot.

#### `stras/input/`

La entrada está separada por función:

- **`helpers/`**: utilidades ligeras para representar/usar entrada de controladores y enviar datos. [controller_input.py](../robot_control/stras/input/helpers/controller_input.py) contiene estructuras auxiliares; [input_client.py](../robot_control/stras/input/helpers/input_client.py) implementa un cliente UDP reutilizable. El emisor XR activo del proyecto también está en [main.gd](../main.gd), fuera de `robot_control`.
- **`transport_and_validation/`**: recepción y validación de datagramas entrantes.
  - [input_server.py](../robot_control/stras/input/transport_and_validation/input_server.py): abre el socket UDP, recibe mensajes y mantiene estadísticas.
  - [input_protocol.py](../robot_control/stras/input/transport_and_validation/input_protocol.py): valida y decodifica el formato de entrada.
  - [input_sequence.py](../robot_control/stras/input/transport_and_validation/input_sequence.py): detecta entradas repetidas, atrasadas o reinicios de secuencia.
  - [latest_slot.py](../robot_control/stras/input/transport_and_validation/latest_slot.py): almacena el mensaje más reciente para no acumular cuadros obsoletos.
- **`mapping_and_limits/`**: convierte posiciones/orientaciones VR en la configuración articular virtual y aplica rangos.
  - [input_mapping.py](../robot_control/stras/input/mapping_and_limits/input_mapping.py): integra el mapeo de manos y cabeza, recentrado y recorte final.
  - [arm_input_mapping.py](../robot_control/stras/input/mapping_and_limits/arm_input_mapping.py): mapeo de las manos a flexión, giro e inserción de los instrumentos.
  - [camera_input_mapping.py](../robot_control/stras/input/mapping_and_limits/camera_input_mapping.py): mapeo de orientación de cabeza a flexión y giro del endoscopio.
  - [mapping_math.py](../robot_control/stras/input/mapping_and_limits/mapping_math.py): operaciones matemáticas comunes, escalas, zonas muertas y lectura de vectores/cuaterniones.
  - [limits.py](../robot_control/stras/input/mapping_and_limits/limits.py): límites virtuales fijos por articulación. Modificar aquí los rangos admisibles del modelo simulado.
  - [input_calibration.py](../robot_control/stras/input/mapping_and_limits/input_calibration.py): lectura y representación de escalas de calibración.
  - [session_limits.py](../robot_control/stras/input/mapping_and_limits/session_limits.py): registra máximos de excursión de entrada para calibrar sensibilidad; no registra ni aplica límites articulares.
  - [joint_mapping.py](../robot_control/stras/input/mapping_and_limits/joint_mapping.py): convierte entradas que ya vienen expresadas como articulaciones normalizadas.

#### `stras/simulation/`

- [constants.py](../robot_control/stras/simulation/constants.py): orden canónico de articulaciones (`QP_ORDER`) y constantes de la simulación. El orden debe coincidir entre mapeo, estado virtual y cinemática.
- [virtual_follower.py](../robot_control/stras/simulation/virtual_follower.py): estado de articulaciones de un seguidor virtual; valida dimensiones, valores finitos y límites. No controla un robot físico.

#### `stras/model/`

Abstracción sobre el modelo cinemático heredado y sus archivos de configuración.

- [model_factory.py](../robot_control/stras/model/model_factory.py): construye el modelo STRAS y carga calibración de cámara.
- [kinematics.py](../robot_control/stras/model/kinematics.py): fachada segura para calcular poses, jacobianos y geometría (secciones) a partir de la configuración articular.
- [config.py](../robot_control/stras/model/config.py): resuelve rutas y lee la lista de configuraciones/calibraciones. Los archivos del modelo están fuera de `robot_control`, bajo `module_main/model_utilities/`.

#### `stras/geometry_output/`

- [geometry_stream.py](../robot_control/stras/geometry_output/geometry_stream.py): construye el paquete JSON de cada cuadro (secciones, pose e intrínsecos de cámara y datos HUD) y lo envía por UDP a Godot. Si cambia el formato de salida, revisar también su receptor en la visualización y la versión de protocolo compartida.

#### `stras/visualization/`

Código Godot que recibe los cuadros y los presenta en la escena XR.

- [stras_receiver.gd](../robot_control/stras/visualization/stras_receiver.gd): coordinador; verifica versión del mensaje y distribuye geometría, cámara y datos HUD.
- [visualization_constants.gd](../robot_control/stras/visualization/visualization_constants.gd): valores por defecto/configuración propios de visualización.
- **`network/`**: transporte de salida Python → Godot. [geometry_udp_receiver.gd](../robot_control/stras/visualization/network/geometry_udp_receiver.gd) recibe datagramas y conserva el último cuadro disponible.
- **`mesh_rendering/`**: conversión de geometría numérica a mallas Godot.
  - [robot_geometry_renderer.gd](../robot_control/stras/visualization/mesh_rendering/robot_geometry_renderer.gd): actualiza las mallas del robot a partir de las secciones recibidas.
  - [tube_mesh_builder.gd](../robot_control/stras/visualization/mesh_rendering/tube_mesh_builder.gd): genera mallas tubulares y convierte coordenadas.
  - [tube_environment.gd](../robot_control/stras/visualization/mesh_rendering/tube_environment.gd): crea el entorno estático del tubo/guía.
- **`display/`**: interfaz y cámaras de visualización.
  - [stras_camera_display.gd](../robot_control/stras/visualization/display/stras_camera_display.gd): configura la pantalla flotante, cámara del endoscopio, vista previa opcional y entorno de escena.
  - [stras_teleop_hud.gd](../robot_control/stras/visualization/display/stras_teleop_hud.gd): presenta indicadores de articulaciones.

Los archivos `.gd.uid` que acompañan algunos scripts son metadatos de Godot; no contienen la lógica que normalmente se modifica.

## Recorrido de un cuadro

1. Godot envía poses de controladores/cabeza al puerto de entrada configurado.
2. `input_server.py` decodifica y valida el paquete; el filtro de secuencia y el buzón conservan la entrada más reciente.
3. `stras_vr_simulator.py` coordina el mapeo de entrada y los límites de `mapping_and_limits/`.
4. `VirtualFollower` conserva la configuración virtual y `Kinematics` calcula la forma del modelo.
5. `geometry_stream.py` serializa el cuadro y lo envía al puerto de geometría.
6. `geometry_udp_receiver.gd` lo recibe; `stras_receiver.gd` distribuye los datos a renderizado, cámara y HUD.

## ¿Dónde empiezo si quiero cambiar…?

| Cambio | Lugar principal |
|---|---|
| Puertos, host o versiones de protocolo | [network_constants.py](../robot_control/network_constants.py) y [network_constants.gd](../robot_control/network_constants.gd) |
| Formato/validación de entrada UDP | [input_protocol.py](../robot_control/stras/input/transport_and_validation/input_protocol.py) y [input_server.py](../robot_control/stras/input/transport_and_validation/input_server.py) |
| Cómo se mueven los brazos con los mandos | `stras/input/mapping_and_limits/arm_input_mapping.py` y `input_mapping.py` |
| Cómo la cabeza mueve el endoscopio | [camera_input_mapping.py](../robot_control/stras/input/mapping_and_limits/camera_input_mapping.py) |
| Escala, zona muerta o cálculo geométrico del mapeo | [mapping_math.py](../robot_control/stras/input/mapping_and_limits/mapping_math.py) |
| Rangos de articulaciones o su orden | [limits.py](../robot_control/stras/input/mapping_and_limits/limits.py) y [constants.py](../robot_control/stras/simulation/constants.py) |
| Archivos/modelo/cinemática | `stras/model/` y `module_main/model_utilities/` |
| Frecuencia, flujo de ejecución o modos del proceso | [stras_vr_simulator.py](../robot_control/stras_vr_simulator.py) |
| Campos enviados de geometría/cámara/HUD | [geometry_stream.py](../robot_control/stras/geometry_output/geometry_stream.py) y [stras_receiver.gd](../robot_control/stras/visualization/stras_receiver.gd) |
| Grosor, secciones, colores o coordenadas de malla | `stras/visualization/mesh_rendering/` |
| Pantalla flotante, cámara o HUD | `stras/visualization/display/` |

Al cambiar un límite o el orden de articulaciones, comprobar las dependencias entre `limits.py`, `constants.py`, los mapeadores y el modelo. Al cambiar el protocolo o los campos transmitidos, actualizar emisor y receptor en conjunto.