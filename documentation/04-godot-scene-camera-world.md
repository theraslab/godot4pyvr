# Godot: archivos, cámara, mundo, luces y geometría visual

## Índice

- [1. Inventario de archivos relevantes](#1-inventario-de-archivos-relevantes)
- [2. Escena principal y jerarquía](#2-escena-principal-y-jerarquía)
- [3. Mundo, sistema de coordenadas y anclaje](#3-mundo-sistema-de-coordenadas-y-anclaje)
- [4. Cámara XR y cámara del endoscopio](#4-cámara-xr-y-cámara-del-endoscopio)
- [5. Luces existentes](#5-luces-existentes)
- [6. Lumen, tubo y curvatura](#6-lumen-tubo-y-curvatura)
- [7. Geometría de brazos y endoscopio](#7-geometría-de-brazos-y-endoscopio)
- [8. Flujo completo de datos](#8-flujo-completo-de-datos)
- [9. Calibraciones](#9-calibraciones)
  - [Calibración óptica de cámara](#calibración-óptica-de-cámara)
  - [Calibración de entrada VR](#calibración-de-entrada-vr)
- [10. Archivos que suelen modificarse](#10-archivos-que-suelen-modificarse)
- [11. Estado visible en la escena](#11-estado-visible-en-la-escena)

Este documento describe la implementación actual de la parte Godot del proyecto. La visualización es una simulación local: Godot recibe geometría por UDP desde el proceso Python y no controla directamente hardware del robot.

## 1. Inventario de archivos relevantes

| Archivo | Tipo | Responsabilidad |
|---|---|---|
| `main.tscn` | Escena | Define la jerarquía raíz `Main`, el rig XR, la cámara de cabeza, los mandos y el mundo de simulación. |
| `main.gd` | Script | Inicializa OpenXR y pas-through, captura mandos/cabeza por cuadro y envía entradas al puerto UDP 9000. También ancla el modelo al torso una sola vez. |
| `mock_input.tscn` | Escena | Crea una escena mínima sin headset real para pruebas. |
| `mock_input.gd` | Script | Envía entradas XR simuladas al puerto 9000. |
| `project.godot` | Configuración | Arranque, motor Godot 4.7, Jolt Physics, render, fondo transparente y OpenXR. |
| `openxr_action_map.tres` | Recurso | Mapa de acciones OpenXR: controles de manos, gatillos, botones y perfiles de dispositivos. |
| `robot_control/network_constants.gd` | Constantes | Host loopback, puertos 9000/9100 y versiones de protocolo 1. |
| `robot_control/stras/visualization/stras_receiver.gd` | Script | Nodo receptor del lado Godot. Distribuye geometría, cámara y HUD. |
| `robot_control/stras/visualization/network/geometry_udp_receiver.gd` | Red | Recibe frames de geometría por el puerto 9100 y conserva únicamente el último disponible. |
| `robot_control/stras/visualization/mesh_rendering/robot_geometry_renderer.gd` | Mallas | Convierte brazos y secciones STRAS a tuberías tridimensionales. |
| `robot_control/stras/visualization/mesh_rendering/tube_mesh_builder.gd` | Utilidad | Construye tubos, tapas opcionales, normales y UV desde una polilínea. |
| `robot_control/stras/visualization/mesh_rendering/tube_environment.gd` | Entorno | Genera el lumen/guía estática que representa el espacio del endoscopio. |
| `robot_control/stras/visualization/display/stras_camera_display.gd` | Cámaras/display | Actualiza la cámara del endoscopio, el plano flotante, el preview opcional y las luces. |
| `robot_control/stras/visualization/display/stras_teleop_hud.gd` | HUD | Indicadores 2D de estado teleoperado sobre el viewport de simulación. |
| `robot_control/stras/visualization/visualization_constants.gd` | Constantes | Umbral mínimo de distancia de cabeza y separación vertical del robot respecto a la cabeza. |
| `01-example.jpg` | Textura | Imagen utilizada como textura albedo del lumen. |
| `*.gd.uid` | Metadatos | Identificadores internos de scripts en Godot; no contienen lógica. |

También existen recursos de integración como `addons/py4godot/`, pero no se usan para este flujo visual porque Godot sólo recibe datos preparados por el proceso Python.

## 2. Escena principal y jerarquía

La escena `main.tscn` tiene esta estructura:

```text
Main
├── XRRig
│   └── XROrigin3D
│       ├── LeftHand (XRController3D)
│       ├── RightHand (XRController3D)
│       └── XRCamera3D
│           └── HUDLabel (Label3D)
└── World
    ├── RobotGeometry (StrasReceiver)
    └── TubeEnvironment
```

### Papel de cada nodo

- `XRRig/XROrigin3D`: origen del espacio rastreado OpenXR. Sus hijos se expresan en coordenadas relativas a ese origen.
- `LeftHand` y `RightHand`: mandos tracker `left_hand/right_hand`, pose `aim`. Permanecen ocultos si no están rastreados.
- `XRCamera3D`: posición y orientación reales de la cabeza VR. Esta cámara controla tanto el usuario como el mapeo EBV/EBH/ER del endoscopio.
- `HUDLabel`: etiqueta flotante a 1.5 unidades delante de la cabeza.
- `World`: contenedor del modelo robotizado y del entorno.
- `RobotGeometry`: recepción UDP y generación del render.
- `TubeEnvironment`: geometría estática del lumen.

## 3. Mundo, sistema de coordenadas y anclaje

### Mundo XR

`main.gd` configura:

- viewport con XR activo;
- fondo transparente;
- color de limpieza transparente;
- modo OpenXR `XR_ENV_BLEND_MODE_ALPHA_BLEND` para pas-through;
- un mundo visible sobre el entorno real del usuario.

El plano flotante de simulación se coloca como hijo de la cámara XR:

- distancia: `1.4` unidades;
- tamaño horizontal predeterminado: `1.0 × 0.53` unidades;
- desplazamiento vertical: `0.10` unidades.

El plano muestra un `SubViewport` separado, aislado del mundo principal. La geometría compartida se replica dentro de ese viewport.

### Sistema de ejes

El modelo puede recibir vectores en un sistema distinto al de Godot. La conversión fija es:

- en `robot_geometry_renderer.gd`, cada punto `(x, y, z)` pasa primero por `robot_to_godot`;
- en `main.gd`, el anclaje aplica una transformación que conserva X, conserva Y y cambia +Z del modelo a la dirección frontal -Z de Godot;
- en la cámara endoscópica, se aplica además la conversión óptica OpenCV → Godot.

La conversión comentada en el código indica:

- modelo óptico OpenCV: +Z hacia delante, +Y hacia abajo;
- cámara Godot: -Z hacia delante, +Y hacia arriba.

### Escala física

Las coordenadas del modelo se describen en milímetros. El proyectil geométrico no realiza una conversión genérica de mm a metros antes de construir las mallas. Por ello, al cambiar la geometría o el entorno debe mantenerse consistente el factor de escala usado por el modelo y por las distancias XR.

### Anclaje de la simulación al usuario

El robot se ancla una sola vez, cuando la cabeza ya está suficientemente lejos del origen:

- distancia mínima de activación: `0.4 m`;
- posición base del modelo: posición de cabeza menos `0.65 m` verticalmente;
- orientación horizontal: yaw de la cabeza;
- el modelo conserva X, Y y la dirección Z indicada anteriormente.

Este nodo representa un anclaje aproximado al torso. No modifica la calibración óptica ni el origen OpenXR.

El nodo `TubeEnvironment` recibe el mismo transform de anclaje y permanece fijo con respecto al mundo, hermano del modelo, aunque las posiciones internas del robot sigan actualizándose.

## 4. Cámara XR y cámara del endoscopio

### Cámara de usuario

`XRCamera3D` es la cámara principal del visor VR. En cada cuadro, `main.gd` obtiene:

- posición global de cabeza;
- pitch Euler X;
- yaw Euler Y;
- roll Euler Z.

Estos datos se envían a Python como `camera.position`, `camera.pitch`, `camera.yaw` y `camera.roll`.

El mapeo actual usa:

- yaw para `EBH`, flexión horizontal;
- pitch para `EBV`, flexión vertical;
- roll para `ER`, giro alrededor del eje óptico;
- posición de cabeza sólo para localizar el torso/entorno; no mueve `ET`.

### Cámara virtual del endoscopio

El Python runner incluye una pose 4×4 y, si está disponible, parámetros intrínsecos de cámara en el frame UDP:

```json
{
  "pose": [[...], [...], [...], [...]],
  "intrinsics": {
    "fx": 428.41654605451595,
    "fy": 417.50091551391404,
    "cx": 393.8487981181133,
    "cy": 274.88158701497525,
    "width": 760,
    "height": 570
  }
}
```

Los valores anteriores proceden de `module_main/cam_calib/Stras_Calib_Results_5param.mat`. También puede aparecer `intrinsics: null` si no se carga el archivo de calibración.

Godot usa esa pose para alinear una `Camera3D` con la punta del endoscopio. Se mantienen sincronizadas:

- la cámara del viewport de simulación;
- la cámara del preview opcional;
- el plano flotante, que muestra el resultado del viewport.

### Transformación de la pose

La matriz se interpreta por bloques como ejes y posición:

- columnas 0–2: base de orientación del modelo;
- columna 3: origen de la cámara;
- posición transformada por `robot_to_godot`;
- orientación transformada por `robot_to_godot * model_basis * optical_to_godot`.

Esto evita mezclar directamente convenciones ópticas OpenCV con la orientación de la cámara Godot.

### Matriz intrínseca activa

A partir del archivo MATLAB actual:

```text
fx = 428.41654605451595
fy = 417.50091551391404
cx = 393.8487981181133
cy = 274.88158701497525
ancho = 760
alto = 570
```

La matriz de parámetros usados por el modelo es:

```text
K = [ fx   0   cx ]
    [  0  fy   cy ]
    [  0   0    1 ]
```

El archivo contiene cinco coeficientes de distorsión `kc`:

```text
[-0.3921513907972485,
  0.1706053630824443,
  0.0009900445398239282,
  0.00018811645215573904,
 -0.038107679361224035]
```

Es importante: `camera_model.py` carga `fc`, `cc`, `kc`, `nx` y `ny`, y usa `kc` para rectificar imágenes. Sin embargo, el paquete UDP que se envía a Godot sólo transmite `fx`, `fy`, `cx`, `cy`, `width` y `height`. Godot no aplica directamente los coeficientes de distorsión; construye un frustum pinhole mediante los intrínsecos enviados.

### Frustum del endoscopio

Si llegan intrínsecos válidos:

- viewport: tamaño recibido, `width × height`;
- plano: relación de aspecto recalculada a partir de la resolución;
- plano cercano: `0.01` unidades;
- plano lejano: `1000.0` unidades;
- escala de vista: `1.5` por defecto;
- frustum calculado con `fx`, `fy`, `cx` y `cy`.

La altura vertical del frustum es:

```text
frustum_height = 2 × near × height / fy × simulation_view_scale
```

El desplazamiento óptico principal es:

```text
offset_x = (cx - width/2) × 2 × near / fx × simulation_view_scale
offset_y = (height/2 - cy) × 2 × near / fy × simulation_view_scale
```

El plano cercano se mantiene muy próximo porque la punta endoscópica está cerca de las puntas de los brazos. `simulation_view_scale` permite alejar visualmente el contenido; valores mayores producen un efecto de zoom-out.

### Cámaras alternativas

- `add_default_camera`: añade una `Camera3D` auxiliar en `(0, 0.05, 0.3)` mirando al origen.
- `show_endoscope_preview`: crea un viewport 640×480 y un contenedor inferior derecho de 320×240.
- Por defecto, el preview está desactivado.

## 5. Luces existentes

### Luz frontal de cámara

Cada cámara creada por `stras_camera_display.gd` recibe un `OmniLight3D` como headlight:

- posición local: origen de la cámara;
- alcance: `800` unidades;
- energía: `1.2`;
- se añade a la cámara de simulación, a la cámara preview y a la cámara auxiliar.

Como el foco es hijo de la cámara, acompaña siempre la dirección de vista.

### Luz direccional del tubo

Dentro del viewport de simulación existe una `DirectionalLight3D` llamada `TubeKeyLight`:

- rotación: `(-35°, -25°, 0°)`;
- energía: `0.7`;
- sombras activadas;
- distancia máxima de sombra direccional: `1000` unidades.

Su propósito es revelar la curvatura y las normales de la superficie del lumen.

### Luz ambiental del viewport

El entorno de la cámara de simulación contiene:

- fondo: color sólido RGB `(0.18, 0.21, 0.26)`;
- fuente ambiental: color;
- color ambiental: `(0.72, 0.76, 0.84)`;
- energía ambiental: `0.55`.

Este fondo y esta iluminación son deliberados para mantener legible el visor flotante. No sustituyen la exposición ni la calibración de la cámara física.

### Material del lumen

El tubo usa `01-example.jpg` con:

- shader de píxel;
- culling deshabilitado;
- rugosidad `0.75`;
- albedo blanco multiplicado por la textura.

La guía central tiene un material cyan sin iluminación:

- albedo/emisión: cyan;
- emisión habilitada.

## 6. Lumen, tubo y curvatura

### Parámetros del entorno

`tube_environment.gd` genera un lumen abierto por sus dos extremos:

| Parámetro | Valor predeterminado | Significado |
|---|---:|---|
| `start_z_mm` | -40 mm | Inicio de la recta, detrás de las bases de canal. |
| `straight_length_mm` | 300 mm | Largo de la sección recta. |
| `bend_radius_mm` | 280 mm | Radio de curvatura del arco. |
| `inner_radius_mm` | 220 mm | Radio interior visual del lumen. |
| `straight_segments` | 24 | Resolución longitudinal de la recta. |
| `bend_segments` | 48 | Resolución longitudinal del arco. |
| `radial_segments` | 24 | Resolución circular de la pared. |
| `texture_repeat_mm` | 100 mm | Separación de repetición UV de la textura. |
| `GUIDE_RADIUS_MM` | 1.2 mm | Grosor de la guía central cyan. |

La geometría se valida antes de construirse. Es necesaria esta condición:

```text
straight_length_mm > 0
inner_radius_mm > 0
bend_radius_mm > inner_radius_mm
```

### Forma: recta más semicírculo

La línea central comienza en Z = `start_z_mm` y avanza 300 mm en Z. Después sigue un arco superior de 180° definido por:

```text
X = bend_radius_mm × (1 - cos(angle))
Y = 0
Z = start_z_mm + straight_length_mm + bend_radius_mm × sin(angle)
```

El arco comienza tangente a +Z y termina orientado hacia -Z. El comentario del código lo describe como un cilindro recto unido a una curva semicircular de 180°.

No existe una geometría tipo toro/toroide en este archivo ni en la malla de las figuras. Si el término “toroide” se usa para referirse a la curva de 180°, técnicamente corresponde a una curva de centro en forma semicircular y no a un toro completo.

### Construcción de mallas

`tube_mesh_builder.gd` genera:

- un anillo circular por cada punto de la línea central;
- dos ejes perpendiculares al vector tangente;
- triángulos entre anillos consecutivos;
- UV longitudinales y circunferenciales si se pide repetición de textura;
- tapas opcionales en el inicio o final;
- normales recalculadas por Godot.

El lumen principal no usa tapas (`cap_start = false`, `cap_end = false`) por ser abierto. La guía tampoco usa tapas.

## 7. Geometría de brazos y endoscopio

### Brazos derecho e izquierdo

`robot_geometry_renderer.gd` espera hasta dos listas principales:

- `right_sections`;
- `left_sections`.

Cada sección llega como una serie de puntos. También puede existir geometría plana como respaldo.

Valores predeterminados:

- radio alternativo: `2.0 mm`;
- segmentos radiales: `12`;
- color proximal izquierdo/derecho: gris casi negro;
- color distal: gris claro;
- diámetro por sección: `3.5 mm`.

Las secciones pueden aumentar o disminuir el radio según `right_section_diameters_mm` y `left_section_diameters_mm`. La malla puede tapar sólo la primera y la última sección válidas.

Los materiales tienen:

- componente metálica especular `0.4`;
- rugosidad `0.4`;
- culling deshabilitado;
- objeto oculto en el nodo fuente y visible replicado en el viewport.

### Endoscopio

El paquete de geometría puede incluir `endoscope_sections`. El receptor actual distribuye las secciones de brazos y la cámara, pero `stras_receiver.gd` no crea una malla específica separada para el endoscopio mediante `robot_geometry_renderer.gd`; la forma principal enviada como geometría sigue procesándose desde `right_sections` y `left_sections` y la cámara sigue la pose `shape.tip_e`.

## 8. Flujo completo de datos

```mermaid
flowchart LR
    VR[OpenXR: cabeza y mandos] -->|UDP 9000| PI[InputServer Python]
    PI --> MAP[Mapeo y límites]
    MAP --> KF[Kinematics STRAS]
    KF --> PK[shape.tip_e + secciones]
    PK -->|UDP 9100| UDP[GeometryUdpReceiver]
    UDP --> SR[StrasReceiver]
    SR --> CAM[Endoscope Camera / Frustum]
    SR --> REN[Robot Geometry Renderer]
    SR --> HUD[Teleop HUD]
    SR --> ENV[Tube Environment]
    CAM --> FVP[SubViewport flotante]
    REN --> FVP
    ENV --> FVP
    FVP --> SCREEN[Pantalla flotante junto a XRCamera3D]
```

## 9. Calibraciones

Existen dos conceptos independientes que no deben confundirse:

### Calibración óptica de cámara

Carga el modelo desde:

`module_main/model_utilities/datafolders.txt` → `cam_calib/Stras_Calib_Results_5param.mat`

Parámetros cargados por `camera_model.py`:

- `fc`: focal `(fx, fy)`;
- `cc`: punto principal `(cx, cy)`;
- `kc`: cinco coeficientes de distorsión;
- `nx`, `ny`: resolución del sensor.

La clase también construye mapas `mapx/mapy` para rectificar imágenes con OpenCV. Godot recibe sólo los intrínsecos válidos para configurar un frustum pinhole.

### Calibración de entrada VR

Es independiente de la calibración óptica. Se almacena en:

- `session_history.jsonl`: históricos de las excursiones máximas observadas en sesiones anteriores;
- `session_limits.json`: mediana consolidada de los campos `input_ranges` usados por el runtime;
- `session_history.jsonl` y `session_limits.json` no forman parte de la calibración óptica MATLAB.

Esta calibración determina la sensibilidad de manos y cabeza. Solo contiene máximos absolutos o de distancia:

- `max_distance_m`: flexión radial de manos;
- `max_abs_offset_m`: desplazamiento de inserción;
- `max_abs_delta_rad`: movimiento angular absoluto de cabeza.

Al iniciar, `InputCalibration.from_session_file()` usa estos valores como full-scale y los limita a entre un tercio y tres veces cada escala por defecto. El mapper normaliza el movimiento respecto de esa escala, limita el resultado a `[-1, 1]` y aplica el resultado a los límites articulares fijos. Por tanto, recalibrar entrada puede cambiar la sensibilidad, pero no amplía ni reemplaza `RobotLimits.default()`.

Los valores físicos mapeados incluyen:

- `BR`, `RR`, `TR`: brazo derecho;
- `BL`, `RL`, `TL`: brazo izquierdo;
- `EBV`, `EBH`, `ER`, `ET`: cuerpo/endoscopio.

ET permanece fijo en el mapeo actual y no se mueve con la posición del usuario.

## 10. Archivos que suelen modificarse

| Objetivo | Archivos |
|---|---|
| Cambiar cámara/jerarquía XR principal | `main.tscn`, `main.gd` |
| Cambiar puertos o versiones UDP | `robot_control/network_constants.gd`, `main.gd` |
| Cambiar intrínsecos o pose del endoscopio | `stras_camera_display.gd`, `geometry_stream.py` |
| Cambiar tamaño/posición del plano flotante | `stras_receiver.gd`, `stras_camera_display.gd` |
| Cambiar luces o iluminación | `stras_camera_display.gd`, `tube_environment.gd` |
| Cambiar tubo/lumen | `tube_environment.gd`, `tube_mesh_builder.gd`, `01-example.jpg` |
| Cambiar brazos y diámetros | `robot_geometry_renderer.gd`, `stras_receiver.gd` |
| Cambiar acciones OpenXR | `openxr_action_map.tres` |
| Cambiar anclaje al usuario | `main.gd`, `visualization_constants.gd` |
| Cambiar calibración óptica | `module_main/cam_calib/Stras_Calib_Results_5param.mat` |
| Cambiar configuración de entrada/calibración | `session_limits.json`, `session_history.jsonl` |

## 11. Estado visible en la escena

En `main.tscn`, `World/RobotGeometry` y `World/TubeEnvironment` comienzan ocultos. La representación visible se crea y se copia a los viewports internos por scripts, no por geometría directamente visible en el nodo fuente.

Esto permite conservar un árbol simple en la escena mientras los scripts generan las mallas dinámicas necesarias para:

- vista flotante;
- preview opcional;
- HUD;
- entorno tubular estático.
