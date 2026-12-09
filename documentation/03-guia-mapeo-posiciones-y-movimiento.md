# Guía de posiciones, mapeo y movimiento virtual

## Para qué sirve esta guía

Esta guía recorre, en el orden en que ocurre, cómo una pose del headset o de una mano termina convertida en la forma visible de STRAS. Está pensada para quien se incorpora al proyecto y necesita entender qué representa cada valor, de qué depende y dónde se aplican los límites.


## Mapa rápido de la pipeline

```mermaid
flowchart LR
    XR[Headset y controllers OpenXR] --> GODOT[Godot: snapshot de poses]
    GODOT --> SERVER[InputServer: valida y conserva el último snapshot]
    SERVER --> ROUTE{¿Incluye joints normalizados?}
    ROUTE -->|Sí| JOINT[Joint mapping: 0..1 a intervalos q]
    ROUTE -->|No| INPUT[ControllerToConfiguration]
    INPUT --> CAMERA[Camera input mapping]
    INPUT --> ARM[Arm input mapping]
    CAMERA --> Q[Vector q en orden QP]
    ARM --> Q
    JOINT --> Q
    LIMITS[Límites virtuales + calibración de sensibilidad] --> INPUT
    LIMITS --> JOINT
    Q --> FOLLOWER[VirtualFollower]
    FOLLOWER --> KIN[Kinematics + module_main]
    KIN --> GEOM[Formas, poses y geometría]
    GEOM --> RENDER[Godot: visualización]
```

La idea esencial es:

**poses absolutas XR → desplazamientos respecto a una referencia neutral → coordenadas de juntas `q` → cinemática directa → geometría → renderizado.**

No se suman velocidades cuadro a cuadro. `dt` puede venir en el snapshot, pero el mapeo actual no lo usa para integrar movimiento.

## 1. Qué datos entran y qué significa “posición”

Godot toma un snapshot de la cámara y de los controllers. Para cada mano se usan principalmente:

- `position`: posición global `x, y, z`, en metros.
- `orientation`: orientación como cuaternión `x, y, z, w`, si está disponible.
- `connected`: indica si el controller está conectado.

La cámara lleva posición global y ángulos `pitch`, `yaw`, `roll` en radianes. La posición de cámara se exige y se valida, pero **no mueve el endoscopio** en el mapper actual: solo se usan sus ángulos.

El mapeo valida que los componentes sean numéricos y finitos. Para cada mano conectada, la primera pose observada se guarda como pose neutral. La mano se interpreta después como un **desplazamiento respecto a esa pose**. La cámara guarda de forma análoga su orientación neutral. Por eso, la postura que se tenga al iniciar puede ser el cero práctico del usuario.

Al detectar el flanco de pulsación (de suelto a presionado) del botón `menu_button` de cualquiera de las manos, se recentran ambas manos y la cámara. Mantener el botón presionado no repite el recentrado. Si una mano se desconecta, pierde su neutral; al reconectarse, su siguiente pose establece una nueva referencia.

## 2. El vector `q`: los grados de libertad

`q` es el estado de configuración del modelo: un vector de diez valores en este orden fijo:

| Índice | Junta | Elemento | Significado | Unidad usada por el modelo |
|---:|---|---|---|---|
| 0 | `BR` | Brazo derecho | Curvatura de flexión | mm⁻¹ |
| 1 | `RR` | Brazo derecho | Orientación del plano de flexión | rad |
| 2 | `TR` | Brazo derecho | Inserción | mm |
| 3 | `BL` | Brazo izquierdo | Curvatura de flexión | mm⁻¹ |
| 4 | `RL` | Brazo izquierdo | Orientación del plano de flexión | rad |
| 5 | `TL` | Brazo izquierdo | Inserción | mm |
| 6 | `EBV` | Endoscopio | Curvatura vertical | mm⁻¹ |
| 7 | `EBH` | Endoscopio | Curvatura horizontal | mm⁻¹ |
| 8 | `ER` | Endoscopio | Giro/roll | rad |
| 9 | `ET` | Endoscopio | Inserción | mm |

Este orden se comparte entre el mapper, `VirtualFollower`, `Kinematics` y `module_main`. No se debe reordenar una lista de valores sin reordenar sus etiquetas de la misma manera.

Una intuición para cada brazo: sus tres valores son **curvatura, orientación del plano y cuánto se inserta**. En el endoscopio hay dos componentes de curvatura, su roll y su inserción.

## 3. Selección de la ruta de entrada

El runner ofrece dos rutas que convergen en `q`:

1. **Ruta de poses VR (la habitual):** cámara + mano izquierda + mano derecha se procesan con `ControllerToConfiguration`. Este compone `CameraInputMapper` y `ArmInputMapper`.
2. **Ruta de juntas normalizadas (entrada programática o de prueba):** si el snapshot contiene `joints`, se esperan las diez etiquetas exactas de `q`, cada una con un número finito entre 0 y 1. `normalized_joints_to_q` convierte cada valor linealmente a su intervalo:

   $$q_i = l_i + n_i (u_i - l_i), \qquad 0 \le n_i \le 1$$

   Aquí $l_i$ y $u_i$ son los límites inferior y superior de esa junta. `0` significa el extremo inferior; `1`, el superior; `0.5`, el punto medio. En esta ruta faltantes, etiquetas extra, booleanos, infinitos o valores fuera de `[0, 1]` se rechazan.

Estas rutas no tienen exactamente el mismo comportamiento. En particular, el mapeo normal de la mano mantiene las inserciones de los brazos entre 30 y 70 mm con los valores por defecto, mientras que la ruta normalizada puede seleccionar cualquier valor del intervalo configurado, que actualmente incluye valores negativos para `TR`/`TL`. El modelo heredado limita internamente esas inserciones a 0–75 mm.

## 4. Camera input mapping: cabeza a endoscopio

El mapeo de cámara compara la orientación actual con la neutral. Cada diferencia angular se envuelve al intervalo $[-\pi, \pi)$, evitando saltos artificiales al cruzar el límite entre $+\pi$ y $-\pi$.

| Movimiento de cabeza | Junta conducida | Observación |
|---|---|---|
| Yaw (giro izquierda/derecha) | `EBH` | Se invierte el signo porque el yaw positivo de Godot gira la vista a la izquierda, mientras la curvatura positiva del modelo dobla a la derecha. |
| Pitch (mirar arriba/abajo) | `EBV` | Se conserva el signo de la diferencia. |
| Roll (inclinar la cabeza) | `ER` | Se conserva el signo de la diferencia. |
| Traslación de la cabeza | Ninguna | Se valida la posición, pero se ignora en el cálculo. |

Las escalas por defecto para llegar al valor máximo son $\pi/4$ para `EBH`/`EBV` y $\pi/2$ para `ER`. Para un desplazamiento angular $\Delta$, el mapeo obtiene una razón $r=\Delta/S$ (donde $S$ es la escala completa), la satura al intervalo $[-1,1]$ y la aplica al límite de junta correspondiente. Así, mover más allá de la escala completa no hace crecer la junta sin límite.

`EBH` y `EBV` describen curvaturas en planos perpendiculares. Se calcula su magnitud combinada; si supera el tope, ambas se reducen proporcionalmente. Esto conserva la dirección de la curvatura diagonal, pero evita que la magnitud conjunta supere el máximo permitido. `ET` se fija a cero: la cabeza no inserta ni retrae el endoscopio en este flujo.

## 5. Arm input mapping: manos a los seis grados de libertad de los brazos

La mano derecha conduce `BR`, `RR`, `TR`; la izquierda conduce `BL`, `RL`, `TL`. Para entender los ejes, primero se toma el desplazamiento de la mano desde su posición neutral: $\Delta x=x-x_0$, $\Delta z=z-z_0$.

El yaw **neutral** de la cámara define los ejes horizontales del usuario. La proyección es:

$$
h = \Delta x\cos\psi_0 - \Delta z\sin\psi_0,
\qquad
f = -\Delta x\sin\psi_0 - \Delta z\cos\psi_0,
$$

donde $h$ es el movimiento lateral, $f$ el movimiento hacia delante/lejos del torso y $\psi_0$ el yaw neutral de cámara. Cuando $\psi_0=0$, la derecha del usuario corresponde a $+X$ y el frente a $-Z$. El movimiento vertical se calcula como $v=y_0-y$ porque Godot usa $+Y$ hacia arriba y la convención del mapeo de flexión necesita invertir ese eje.

### 5.1 Flexión: `BR` / `BL`

La distancia radial en el plano lateral-vertical es $d=\sqrt{h^2+v^2}$. Existe una zona muerta de 5 mm para que pequeñas vibraciones del tracking no produzcan flexión. Fuera de ella, la distancia se convierte en una proporción entre cero y uno:

$$
m = \operatorname{clip}\!\left(\frac{d-0.005}{S_B-0.005},\,0,\,1\right),
\qquad
q_B = s\,m\,K_s.
$$

$S_B$ es la distancia de escala completa (15 cm por defecto, ajustable por calibración), $K_s$ es el límite de curvatura para el signo elegido y $s$ el signo de la rama. En palabras: dentro de la zona muerta no hay flexión; al alcanzar la escala completa se alcanza el límite de curvatura; más allá, la flexión queda saturada.

El ángulo $\operatorname{atan2}(v,h)$ determina el plano de flexión y se convierte en `RR` o `RL`. Cerca de $\pm90^\circ$ existen representaciones equivalentes de la misma forma física que cambian el signo de curvatura y rotan el plano aproximadamente $180^\circ$. `mapping_math.map_bend` conserva la rama previa con una histéresis de 10° para reducir saltos visuales.

### 5.2 Orientación del plano y giro de muñeca: `RR` / `RL`

`RR`/`RL` reciben el ángulo del plano de flexión, más el giro de muñeca alrededor del eje local $-Z$ del controller. El giro se obtiene de la orientación neutral y la actual, no de la posición. Se normalizan los cuaterniones antes de operar, se elige el arco angular corto, se descarta la parte de giro que no está alrededor del eje definido y se envuelve el resultado a $[-\pi,\pi)$. Cambios de roll menores de 1° se tratan como cero.

Si el snapshot no trae orientación de controller, la contribución de roll es cero. El roll de muñeca tiene ganancia 1:1 en radianes; no se usan actualmente trigger, grip ni sticks para generar estos valores.

### 5.3 Inserción de brazo: `TR` / `TL`

La proyección frontal $f$ determina inserción: mover la mano hacia delante extiende el instrumento y moverla hacia el torso lo retrae. El desplazamiento se divide por una escala completa de 25 cm por defecto y se satura entre $-1$ y $1$.

El valor se centra en una posición visible de 50 mm. El recorrido se limita por los límites y por una excursión simétrica máxima de 20 mm. Con los intervalos actuales, el resultado del mapper es 30–70 mm. De este modo, 25 cm de movimiento de mano no significan 25 cm de desplazamiento de instrumento: son la escala que lleva desde el centro hasta el recorrido disponible.

## 6. Qué hace `mapping_math`

`mapping_math.py` reúne operaciones pequeñas que necesitan los mappers. No contiene el ciclo de entrada ni calcula por sí solo el modelo completo:

- **Validación de escala y vectores:** rechaza escalas no positivas, componentes no numéricos y valores no finitos.
- **Normalización de cuaterniones:** pone la orientación en una representación de longitud unitaria antes de calcular el giro.
- **Extracción de twist firmado:** obtiene el giro corto alrededor de un eje local y descarta el swing fuera de ese eje.
- **`wrap_angle`:** lleva un ángulo a $[-\pi,\pi)$.
- **`scaled_offset`:** transforma una excursión con escala completa a un límite de junta, saturando el cociente a $[-1,1]$ y respetando el límite de cada signo.
- **`map_bend`:** combina magnitud de desplazamiento, zona muerta, límite de curvatura y ángulo del plano, además del control de rama con histéresis.

### Normalización, clamping, clipping y saturación

Estos términos suelen usarse como sinónimos de forma informal, pero en el código se refieren a etapas diferentes:

- **Normalizar** es expresar un dato en una escala o forma estándar. Ejemplos: convertir el cuaternión a longitud uno; expresar una excursión como razón respecto a una escala completa; o aceptar explícitamente las entradas normalizadas `[0,1]` de la ruta `joints`. Normalizar no significa por sí mismo limitar los valores de `q`.
- **Clamping / saturación** limita una magnitud durante un mapeo. Por ejemplo, una razón de movimiento mayor que 1 se usa como 1, de modo que un movimiento muy grande no exceda el máximo mapeado.
- **Clipping** es el nombre de la operación final `numpy.clip` del mapper compuesto: fuerza cada componente del vector a quedar dentro de su límite inferior y superior, y produce `sent_q` a partir de `mapped_q`.
- **Zona muerta** no es un límite articular: es una región de movimiento pequeño que deliberadamente produce cero.

La salida de diagnóstico permite comparar `mapped_q` (antes del clip final) y `sent_q` (después), así como ver si una junta fue saturada o recortada.

## 7. Límites articulares y calibración de sensibilidad

Los límites por defecto son intervalos del **modelo virtual**:

| Juntas | Límite inferior | Límite superior |
|---|---:|---:|
| `BR`, `BL` | $-\pi/(2\cdot18.5)$ mm⁻¹ | $+\pi/(2\cdot18.5)$ mm⁻¹ |
| `RR`, `RL` | −160° | +160° |
| `TR`, `TL` | −10 mm | 72 mm |
| `EBV`, `EBH` | $-\pi/(2\cdot185)$ mm⁻¹ | $+\pi/(2\cdot185)$ mm⁻¹ |
| `ER` | −90° | +90° |
| `ET` | −100 mm | 95 mm |

Hay dos conceptos separados:

- **Límite articular:** rango permitido para un valor del modelo, definido por `RobotLimits.default()`.
- **Escala de sensibilidad:** cuánto desplazamiento de mano o ángulo de cabeza hace falta para recorrer ese rango, definido por `InputCalibration`.

La calibración de sesión puede modificar escalas de entrada, pero limita cada valor a entre un tercio y tres veces la escala por defecto. Solo consume los campos `input_ranges` de `session_limits.json`; unos campos `lower`/`upper` de observaciones no sustituyen por sí mismos los límites virtuales fijos.

En el mapper normal, la inserción de brazos se restringe además a un home y recorrido simétrico que caben dentro del intervalo, y `ET` está fijado en cero. En el camino de salida general se aplica el clip final junta por junta. Más tarde, el modelo `module_main` también limita internamente la inserción de cada brazo al intervalo físico de su primera sección (0 a su longitud configurada). Es una protección del modelo legado, no reemplaza los límites del mapper.

## 8. `module_main`: de las juntas a las posiciones y formas

El paquete `module_main/model_utilities` aporta el modelo matemático heredado reutilizado por este proyecto. La fábrica de modelos crea:

- un `robot_model` derecho desde `robot_config_right.txt`;
- un `robot_model` izquierdo desde `robot_config_left.txt`;
- un modelo de dos curvaturas para el endoscopio desde `robot_config_endoscope.txt`;
- un `StrasModel` que combina los tres.

En las configuraciones actuales, cada brazo tiene secciones de 75, 18.5 y 15.8 mm; el endoscopio, de 60, 185 y 10 mm. La sección activa para flexión es la segunda (`active=0,1,0`). Las posiciones de canal de los brazos respecto al canal de cámara son laterales, con signo opuesto entre derecha e izquierda (±13.3 mm) y un desplazamiento vertical de 6.2 mm. Las transformaciones base también incluyen el desplazamiento longitudinal y la orientación nominal configurados.

Para un brazo, `module_main` interpreta sus tres componentes de `q` como curvatura, orientación del plano y longitud de inserción. Calcula transformaciones de sección y su composición para encontrar la pose final y la forma. El endoscopio se calcula primero; su pose coloca los brazos en el marco móvil correspondiente. Esto significa que la posición final de la punta de un brazo depende de sus propias juntas **y** de la pose del endoscopio.

La clase `Kinematics` adapta esa API heredada: valida que `q` tenga diez elementos finitos, llama al cálculo de poses o de formas y devuelve copias protegidas de las matrices, jacobianos y puntos de las secciones. **No aplica límites articulares** por sí misma. Esos límites pertenecen a la capa de mapeo/`VirtualFollower`.

En los resultados, una matriz homogénea expresa la pose (orientación y posición) de una punta. Las polilíneas o secciones describen la forma que Godot puede dibujar. `module_main` opera con longitudes en milímetros; la conversión de coordenadas necesaria para dibujar en la escena pertenece a la capa de visualización.

## 9. Qué depende de qué

- Mover una mano lateral o verticalmente cambia la magnitud y dirección de flexión de su brazo (`BR`/`BL` y `RR`/`RL`).
- Cambiar la orientación de esa mano alrededor del eje local definido cambia `RR`/`RL`, incluso si la posición no cambia.
- Mover una mano hacia delante o atrás cambia solo la inserción de su brazo (`TR`/`TL`) en el mapper actual.
- Girar o inclinar la cabeza cambia `EBH`, `EBV` o `ER`; trasladar la cabeza no cambia `q`.
- La pose del endoscopio afecta las posiciones globales de los dos brazos, porque sus formas se componen dentro del marco del endoscopio.
- Cambiar los límites cambia el intervalo permitido; cambiar la calibración cambia la sensibilidad con que la entrada recorre ese intervalo.
- La cinemática calcula la consecuencia geométrica de `q`; el renderizador decide cómo mostrar esa geometría, pero no cambia la entrada mapeada.

## 10. Tras el cálculo: estado y visualización

El runner elige el snapshot más reciente aceptado, calcula `q`, actualiza `VirtualFollower` y solicita a `Kinematics` la geometría. El flujo de salida transmite los puntos, secciones y poses al receptor de Godot, que los convierte en elementos visibles.

Por tanto, si el resultado visual no coincide con lo esperado, conviene localizar primero la etapa:

1. **La pose no llega o está congelada:** comprobar OpenXR, el snapshot y la recepción.
2. **La pose llega, pero `q` no responde:** revisar neutral, ejes, zona muerta, escala de sensibilidad y mapeador correspondiente.
3. **`q` responde, pero se detiene en un extremo:** revisar saturación, límites y clip final.
4. **`q` parece correcto, pero la forma no:** revisar orden QP, unidades y los modelos/configuraciones de `module_main`.
5. **La forma es correcta pero se ve mal colocada:** revisar transformación de coordenadas, anclaje y renderizado de Godot.

Los diagnósticos de `ControllerToConfiguration` son especialmente útiles: muestran los desplazamientos proyectados, escala cruda/usada, zona muerta, saturación, límites y valores antes/después del clip.

## Archivos principales para seguir el código

- Orquestación y selección de ruta: [robot_control/stras_vr_simulator.py](robot_control/stras_vr_simulator.py)
- Composición de mapeadores y clip final: [robot_control/stras/input/mapping_and_limits/input_mapping.py](robot_control/stras/input/mapping_and_limits/input_mapping.py)
- Manos y brazos: [robot_control/stras/input/mapping_and_limits/arm_input_mapping.py](robot_control/stras/input/mapping_and_limits/arm_input_mapping.py)
- Cabeza y endoscopio: [robot_control/stras/input/mapping_and_limits/camera_input_mapping.py](robot_control/stras/input/mapping_and_limits/camera_input_mapping.py)
- Matemática compartida: [robot_control/stras/input/mapping_and_limits/mapping_math.py](robot_control/stras/input/mapping_and_limits/mapping_math.py)
- Límites y sensibilidad: [robot_control/stras/input/mapping_and_limits/limits.py](robot_control/stras/input/mapping_and_limits/limits.py) y [robot_control/stras/input/mapping_and_limits/input_calibration.py](robot_control/stras/input/mapping_and_limits/input_calibration.py)
- Entrada articular normalizada: [robot_control/stras/input/mapping_and_limits/joint_mapping.py](robot_control/stras/input/mapping_and_limits/joint_mapping.py)
- Estado virtual y cinemática: [robot_control/stras/simulation/virtual_follower.py](robot_control/stras/simulation/virtual_follower.py) y [robot_control/stras/model/kinematics.py](robot_control/stras/model/kinematics.py)
- Construcción del modelo: [robot_control/stras/model/model_factory.py](robot_control/stras/model/model_factory.py)
- Modelo/configuración heredados: [module_main/model_utilities/robot_model.py](module_main/model_utilities/robot_model.py), [module_main/model_utilities/stras_model.py](module_main/model_utilities/stras_model.py), [module_main/model_utilities/robot_config_right.txt](module_main/model_utilities/robot_config_right.txt), [module_main/model_utilities/robot_config_left.txt](module_main/model_utilities/robot_config_left.txt) y [module_main/model_utilities/robot_config_endoscope.txt](module_main/model_utilities/robot_config_endoscope.txt)
- Pruebas de mapeo y cinemática: [robot_control/tests/test_input_mapping.py](robot_control/tests/test_input_mapping.py) y [robot_control/tests/test_kinematics.py](robot_control/tests/test_kinematics.py)
