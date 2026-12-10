# Pipeline general del proyecto

## Índice

- [Visión general: arquitectura Server / Client](#visión-general-arquitectura-server--client)
- [Recorrido resumido](#recorrido-resumido)
- [1. Orquestador](#1-orquestador-punto-de-entrada-del-pipeline)
- [2. OpenXR](#2-openxr)
- [3. Godot](#3-godot)
- [4. Controllers](#4-controllers-entrada)
- [5. Límites y procesamiento del input](#5-límites-y-procesamiento-del-input)
- [6. Entrada y salida](#6-entrada-y-salida-los-dos-ports)
- [7. Virtual follower](#7-virtual-follower)
- [8. Model factory](#8-model-factory)
- [9. Kinematics](#9-kinematics)
- [10. Geometría y visualización](#10-diferencia-entre-geometry-output-y-visualizationmesh_rendering)
- [Glosario](#glosario)

## Visión general: arquitectura Server / Client

Este proyecto es una simulación VR de STRAS, no una interfaz de control de un robot físico. Su objetivo es tomar el movimiento de la cabeza y los controllers, calcular qué configuración tendría el modelo virtual y mostrar su forma dentro de una escena Godot.

La arquitectura se entiende mejor como dos programas que trabajan coordinadamente:

- **Godot** es el lado visual y el cliente de entrada: conoce OpenXR, lee el XR rig y muestra la geometría recibida.
- **Python** es el servidor de procesamiento: recibe los snapshots de entrada, crea una configuración válida del modelo, calcula cinemática y devuelve la geometría a Godot.

Ambos procesos están relacionados a través de enlaces locales de datos. Godot envía el estado XR al **input protocol port** y Python responde por el **geometry port**. Además, el flujo solo conserva o procesa la información necesaria para mantener la simulación actualizada; no acumula ni envía movimientos como comandos a hardware.

```mermaid
flowchart LR
    R[Runner: stras_vr_simulator] -->|construye y coordina| IS[InputServer]
    R -->|construye| MF[Model factory]
    R -->|inicializa| VF[VirtualFollower]
    XR[Headset y controllers] -->|tracking de cámara y manos| O[OpenXR]
    G[Godot: XRRig y escena principal] -->|configuración de la sesión XR| O
    O -->|poses y estado hacia Godot| G
    G -->|snapshot conceptual del estado XR| IS
    IS -->|entrada más reciente validada| MAP[Mapeo de input]
    DL[Límites virtuales por defecto] -->|intervalos seguros del modelo| MAP
    MAP -->|configuración limitada de juntas| VF
    MF -->|modelo STRAS preparado| K[Kinematics]
    VF -->|estado virtual actual| K
    K -->|formas y poses calculadas| GO[geometry output]
    GO -->|frames al geometry port| REC[Receptor geométrico de Godot]
    REC -->|geometría disponible para mostrar| VIS[visualization: mesh_rendering]
    VIS -->|meshes y vista del endoscopio| USER[Usuario VR]

    CALR[Modo calibration] -.->|excursiones máximas de input| RH[session_history.jsonl]
    RH -.->|resumen agregado por mediana| SL[session_limits.json]
    SL -.->|solo rangos de sensibilidad utilizables| IC[InputCalibration]
    IC -.->|escala de sensibilidad| MAP
```

### Recorrido resumido

1. `robot_control/stras_vr_simulator.py` prepara el servidor de entrada, carga el modelo, construye la cinemática y crea el estado virtual inicial.
2. Al arrancar, carga los límites virtuales por defecto y, si existe, una calibración consolidada de sesiones anteriores.
3. OpenXR entrega poses y estado a Godot; el `XRRig` convierte ese seguimiento en una instantánea de entrada.
4. `InputServer` conserva el estado XR válido más reciente y evita que una cola atrasada retarde la simulación.
5. El mapeo transforma el estado XR en una configuración limitada de las juntas virtuales.
6. `VirtualFollower` mantiene esa configuración y la entrega a `Kinematics`.
7. `Kinematics` calcula las formas y poses de los brazos y el endoscopio.
8. `geometry output` prepara esos resultados y los envía a Godot por el geometry port.
9. `visualization/mesh_rendering` construye o actualiza los meshes visibles y presenta el resultado al usuario.

En conjunto, el pipeline puede verse como un bucle: **movimiento percibido por XR → configuración virtual → cálculo geométrico → imagen VR**.

## 1. Orquestador: punto de entrada del pipeline

`robot_control/stras_vr_simulator.py` es el archivo que reúne las piezas anteriores y controla el ciclo principal. Al iniciar, carga los límites virtuales, prepara la calibración disponible, construye el modelo y el estado virtual, abre el receptor de entrada y el envío geométrico. Después lee el estado XR más reciente y conecta esa entrada con cinemática y visualización.

Este módulo no sustituye a los demás componentes: los crea, los coordina y decide cuándo ejecutar cada actualización. Para seguir el código en orden, comienza aquí y luego navega hacia los módulos que crea o invoca.

## 2. OpenXR

OpenXR es el runtime de XR externo que realiza el seguimiento del headset y los controllers. Se inicia y configura desde Godot a través de la interfaz `OpenXR`; proporciona a Godot las poses necesarias para el `XRRig`, pero no conoce ni calcula el modelo STRAS.

| Envía | Recibe |
|---|---|
| Al Godot y a su `XRRig`: poses y estado de seguimiento de la cámara y los controllers. | Desde Godot: solicitudes de configuración de la sesión XR, como el modo de presentación y mezcla de la vista. |

**Dónde buscar:** integración de XR y captura de snapshots en `main.gd`; configuración de acciones en `openxr_action_map.tres`; habilitación general en `project.godot`.

## 3. Godot

Godot ocupa dos roles dentro del pipeline. Como parte cliente, obtiene el estado XR y lo entrega a Python; como receptor de salida, obtiene la geometría calculada y la incorpora a la escena. El nodo principal también establece el anclaje visual del modelo una vez respecto de la posición inicial del usuario.

| Envía | Recibe |
|---|---|
| Al `InputServer` de Python: una instantánea conceptual del estado XR de la cámara y ambos controllers por el input protocol port. | De OpenXR: poses y controles del headset y los controllers. Del **geometry port** de Python: geometría actualizada del modelo STRAS. |

Godot no calcula la cinemática ni decide directamente la forma final de los instrumentos; convierte el resultado recibido en elementos visuales utilizables por la escena.

**Dónde buscar:** entrada principal y XR rig en `main.gd` y `main.tscn`; constantes compartidas en `robot_control/network_constants.gd`.

## 4. Controllers: entrada

Los controllers de XR son la fuente principal de movimiento. Sus posiciones, orientaciones y controles llegan a través de OpenXR y los nodos `XRController3D` dentro del `XRRig` de Godot. Godot toma esa información junto con la pose de la cámara y construye una instantánea completa del estado del usuario.

Las poses suelen utilizarse como desplazamientos respecto de una referencia neutral capturada al iniciar el seguimiento o al solicitar un recentrado. De esta manera, el movimiento absoluto no depende de una integración continua a lo largo del tiempo. Para trabajar sin VR hardware, `mock_input.gd` puede generar una entrada simulada por la misma ruta.

**Dónde buscar:** captura VR en `main.gd`; prueba sin headset en `mock_input.gd`; lectura reutilizable en `robot_control/stras/input/helpers/controller_input.py`.

## 5. Límites y procesamiento del input

Antes de traducir repetidamente el movimiento XR, el runner carga dos niveles de configuración distintos. `RobotLimits.default()` define los intervalos fijos de la configuración virtual y no representa límites físicos de hardware. `InputCalibration` conserva una escala de sensibilidad por defecto y puede reemplazarla temporalmente con rangos consolidados de sesiones cuando están disponibles.

La calibración separa dos preguntas:

- Los límites virtuales indican hasta dónde puede llegar cada configuración del modelo.
- `input_ranges` indica cuánto movimiento XR se observó como máximo durante una sesión y determina cuánto movimiento se necesita para alcanzar el límite correspondiente.

En modo **calibration**, `SessionLimitRecorder` observa las excursiones de entrada reportadas por el mapper. Para cada control conserva únicamente la magnitud máxima observada: distancia para flexión de brazos, desplazamiento absoluto para inserción y ángulo absoluto para EBH/EBV/ER. Al finalizar agrega una instantánea a `session_history.jsonl` y calcula con mediana un resumen consolidado en `session_limits.json`, con la forma:

```json
{
  "input_ranges": {
    "BR": {"max_distance_m": 0.2149},
    "TR": {"max_abs_offset_m": 0.3093},
    "EBH": {"max_abs_delta_rad": 0.2571}
  }
}
```

Al iniciar en modo normal, `InputCalibration.from_session_file()` convierte esos máximos en escalas full-scale calibradas. Cada escala se limita a entre un tercio y tres veces su escala por defecto. Por ejemplo, la flexión de brazos usa por defecto `0.15 m`, por lo que una escala calibrada queda entre `0.05 m` y `0.45 m`. El movimiento normalizado se calcula como `delta / calibrated_full_scale`, se limita a `[-1, 1]`, y se aplica al límite fijo correspondiente.

Esto ajusta sensibilidad, no límites articulares. La sesión no puede ampliar un intervalo virtual ni reemplazar `RobotLimits.default()`. El clip final, junta a junta, sigue siendo una protección independiente en `ControllerToConfiguration`.

### Clamping de entrada y clipping final

El pipeline usa dos protecciones consecutivas, que conviene no confundir:

1. **Clamping durante el mapeo.** Las magnitudes y razones de entrada se limitan a una escala normalizada antes de transformar el movimiento en grados de libertad. Por ejemplo, `offset / full_scale` se limita a `[-1, 1]`, y una distancia radial mayor que la escala completa se satura a uno. Esto controla sensibilidad y evita que el cociente crezca sin límite.

2. **Clipping final del vector.** Después de combinar brazo y cámara, `input_mapping.py` ejecuta:

   ```python
   sent_q = np.clip(mapped_q, self._limits.lower, self._limits.upper)
   ```

   Así, aunque un mapper calculase un valor fuera de su intervalo, `sent_q` conserva únicamente valores admitidos por `RobotLimits.default()`. Los diagnósticos permiten comparar `mapped_q` con `sent_q` mediante `final_limit_clipped`.

Estas operaciones cumplen propósitos diferentes:

- `clamping`: limita una razón intermedia o evita que una magnitud normalizada exceda `[-1, 1]`.
- `clipping`: recorta el vector completo de configuraciones a los límites inferiores y superiores de cada junta.
- `saturación`: término habitual para describir el clamp de magnitudes o ratios; no modifica el límite articular.
- `zona muerta`: región deliberada que produce cero y no debe confundirse con el clipping final.

La cadena completa es: dato XR → normalización respecto de la escala calibrada → clamp del ratio → cálculo de `q` dentro de los límites fijos → clip final del vector → `sent_q` al estado virtual.

El primer paso de procesamiento normaliza los datos que llegan desde las fuentes. Los controles accionables se llevan a escalas coherentes y los ejes firmados conservan su dirección. Esto evita que los detalles físicos de cada dispositivo condicionen directamente la configuración del modelo.

A continuación, los desplazamientos y orientaciones neutrales se traducen a una configuración virtual de juntas. El clamping aplica los límites finales para que ningún grado de libertad exceda el intervalo válido del modelo. La normalización resuelve diferencias de escala; el clamping evita estados fuera de los límites de la simulación.

Para seguir este flujo, comienza en `limits.py` y `input_calibration.py`, continúa en `session_limits.py` y los mappers de brazo/cámara, y finaliza consultando la carga hecha por `stras_vr_simulator.py`.

**Dónde buscar:** límites y calibración en `robot_control/stras/input/mapping_and_limits/limits.py`, `input_calibration.py` y `session_limits.py`; mapeo compuesto en `input_mapping.py`; conversiones en `joint_mapping.py`.

## 6. Entrada y salida: los dos ports

El **input protocol port** representa el extremo de recepción de información XR. `InputServer` valida cada snapshot y mantiene solamente el estado aceptado más reciente, evitando que Python tenga que procesar una cola antigua de movimiento. El runner utiliza ese estado para actualizar la simulación.

El **geometry port** representa el extremo de respuesta hacia Godot. `GodotGeometrySender` envía las formas calculadas y la información visual asociada. El receptor de Godot conserva únicamente el frame geométrico más reciente y entrega ese resultado al resto de la visualización.

**Dónde buscar:** entrada en `robot_control/stras/input/transport_and_validation/input_server.py`; salida en `robot_control/stras/geometry_output/geometry_stream.py`; recepción en `robot_control/stras/visualization/network/geometry_udp_receiver.gd`. Los valores compartidos por ambos lados están en `robot_control/network_constants.gd` y `robot_control/network_constants.py`.

## 7. Virtual follower

`VirtualFollower` es el contenedor del estado actual de la simulación. Después del procesamiento del input, recibe la configuración válida de las juntas y la conserva en el orden usado por el modelo. En el ciclo siguiente, esa configuración sirve como entrada para la cinemática.

Su importancia es que separa el estado virtual del transporte y del hardware: puede actualizarse con movimientos XR o con entradas simuladas, pero nunca genera comandos físicos ni se comunica con un robot real.

**Dónde buscar:** `robot_control/stras/simulation/virtual_follower.py`; actualización y uso durante el ciclo principal en `robot_control/stras_vr_simulator.py`.

## 8. Model factory

La **model factory** prepara el modelo antes de iniciar el flujo recurrente. Desde los archivos de configuración de `module_main`, ensambla las representaciones de los brazos derecho e izquierdo y del endoscopio. También carga, cuando está disponible, la calibración óptica usada por la vista asociada al endoscopio.

El resultado es entregado a la cinemática y usado por el runner para calcular todas las formas posteriores. La separación con el resto del pipeline permite que el modelo se configure una vez y el movimiento se procese continuamente.

**Dónde buscar:** `robot_control/stras/model/model_factory.py`; datos y configuraciones de modelo en `module_main/model_utilities/`.

## 9. Kinematics

La cinemática es el punto donde una configuración abstracta se transforma en geometría. A partir del estado almacenado en `VirtualFollower`, calcula las posiciones y formas de los instrumentos como las necesita la visualización. De este modo, el movimiento XR ya no se representa como un simple valor de entrada: pasa a describir dónde está y cómo se orienta el modelo virtual.

La cinemática consume el modelo creado por la model factory y entrega sus resultados a `geometry output`. No recibe directamente snapshots XR ni decide cómo se muestran los meshes en Godot.

**Dónde buscar:** `robot_control/stras/model/kinematics.py`; integración en el ciclo principal de `robot_control/stras_vr_simulator.py`.

## 10. Diferencia entre `geometry output` y `visualization/mesh_rendering`

`geometry output` pertenece a Python y prepara la representación calculada por la cinemática para enviarla a Godot por el geometry port.

`visualization/mesh_rendering` pertenece a Godot y convierte esa representación recibida en meshes visibles dentro de la escena, incluida la vista simulada y la previsualización del endoscopio.

Así queda explícito el límite: **geometry output transmite geometría calculada**, mientras que **visualization/mesh_rendering la transforma en elementos visuales**.

**Dónde buscar:** transmisión en `robot_control/stras/geometry_output/geometry_stream.py`; coordinación en `robot_control/stras/visualization/stras_receiver.gd`; construcción de meshes en `robot_control/stras/visualization/mesh_rendering/`.

## Glosario

- **XR rig:** conjunto de nodos Godot que representa la cámara y los controllers en la escena.
- **InputServer:** receptor Python que valida entrada XR y conserva la instantánea aceptada más reciente.
- **VirtualFollower:** estado local simulado de las juntas STRAS; no controla hardware.
- **Model factory:** ensamblaje inicial del modelo STRAS y su calibración asociada.
- **Kinematics:** cálculo de poses y formas a partir de la configuración de juntas.
- **RobotLimits:** límites fijos del modelo virtual usados por la simulación.
- **InputCalibration:** sensibilidad de entrada derivada de sesiones o definida por valores por defecto.
- **session_history.jsonl:** historial de sesiones de calibración.
- **session_limits.json:** resumen consolidado usado como calibración opcional al iniciar.
- **geometry output:** preparación y envío Python de la geometría hacia Godot.
- **visualization/mesh_rendering:** construcción y actualización de meshes dentro de Godot.
