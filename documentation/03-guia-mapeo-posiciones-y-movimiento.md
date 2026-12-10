# Guía de posiciones, mapeo y movimiento virtual

## Índice

- [Para qué sirve esta guía](#para-qué-sirve-esta-guía)
- [Mapa rápido de la pipeline](#mapa-rápido-de-la-pipeline)
- [1. Qué datos entran y qué significa “posición”](#1-qué-datos-entran-y-qué-significa-posición)
- [2. El vector `q`](#2-el-vector-q-los-grados-de-libertad)
- [3. Selección de la ruta de entrada](#3-selección-de-la-ruta-de-entrada)
- [4. Camera input mapping](#4-camera-input-mapping-cabeza-a-endoscopio)
- [5. Arm input mapping](#5-arm-input-mapping-manos-a-los-seis-grados-de-libertad-de-los-brazos)
  - [Flexión: `BR` / `BL`](#51-flexión-br--bl)
  - [Orientación del plano y giro de muñeca](#52-orientación-del-plano-y-giro-de-muñeca-rr--rl)
  - [Inserción: `TR` / `TL`](#53-inserción-de-brazo-tr--tl)
- [6. Qué hace `mapping_math`](#6-qué-hace-mapping_math)
  - [Normalización, clamping, clipping y saturación](#normalización-clamping-clipping-y-saturación)
  - [Constantes y relación con la calibración](#constantes-de-sensibilidad-y-comportamiento-relevancia-e-influencia)
- [7. Límites articulares y calibración](#7-límites-articulares-y-calibración-de-sensibilidad)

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

Estos conceptos están relacionados, pero cumplen funciones distintas y aparecen en etapas consecutivas del procesamiento:

1. **Normalización:** convierte una excursión física o angular a una razón adimensional respecto de la escala completa.
2. **Clamping/saturación de la escala:** limita las razones intermedias al intervalo normalizado que puede representar el mapper.
3. **Clipping final:** vuelve a aplicar los límites reales de cada articulación al vector completo antes de enviarlo al modelo.

#### 1. Normalizar y clamping durante el mapeo

El _clamping_ mantiene un resultado dentro de límites conocidos antes de usarlo para calcular `q`. En Python se expresa habitualmente como:

```python
limited_value = max(minimum, min(maximum, value))
```

Por ejemplo, `scaled_offset()` normaliza un desplazamiento respecto de la escala y después limita el cociente:

```python
ratio = max(-1.0, min(1.0, offset / full_scale))
```

Así, el valor pasa a ser una proporción válida:

- `-1.0` representa el límite negativo correspondiente.
- `0.0` representa la posición neutral o sin movimiento.
- `1.0` representa el límite positivo correspondiente.
- `offset / full_scale = 2.0` se limita a `1.0`; no se permite que siga creciendo.

Para flexión de brazo, `mapping_math.map_bend()` hace lo mismo con una magnitud entre cero y uno:

```python
magnitude = min(1.0, max(0.0,
    (distance - DEADZONE_M) / (full_scale - DEADZONE_M)))
```

La zona muerta de 5 mm se descuenta primero. El resultado negativo se convierte en cero y cualquier resultado mayor que uno se convierte en uno. Esta saturación evita que movimientos mayores que la escala completa hagan crecer la curvatura, pero no cambia los límites del modelo.

En inserción y cámara aparecen las mismas operaciones de clamping:

- `arm_input_mapping.py` limita `insertion_ratio` a `[-1, 1]`.
- `camera_input_mapping.py` limita `ratio_used` a `[-1, 1]`.
- `mapping_math.py` limita el cociente de offsets firmados y magnitudes de flexión.

En todos estos casos el término **clamp** describe que se limita una razón o magnitud intermedia derivada de la entrada.

#### 2. Aplicación al límite fijo y clipping final

Una vez calculado el vector de articulaciones, `input_mapping.py` ejecuta el clip final junta por junta:

```python
mapped_q = np.array([values[joint] for joint in QP_ORDER], dtype=np.float64)
sent_q = np.clip(mapped_q, self._limits.lower, self._limits.upper)
```

Aquí `numpy.clip()` limita directamente cada componente de `mapped_q` al intervalo correspondiente de `self._limits.lower` y `self._limits.upper`. El resultado se guarda como `sent_q` y es el vector que continúa hacia el estado virtual.

Por ejemplo, si `mapped_q` contiene `BR = 0.90` pero el límite superior de `BR` es `0.80`, el clip final devuelve:

```text
mapped_q[BR] = 0.90
sent_q[BR]   = 0.80
```

Este recorte protege el vector completo frente a errores del mapeo, desbordamientos, cambios futuros de mappers o incompatibilidades entre fuentes de entrada. Es independiente de la calibración de sensibilidad:

- La calibración puede hacer que el usuario llegue antes o después al extremo normalizado.
- El clipping final impide que el resultado enviado exceda el intervalo virtual fijo.

#### 3. Secuencia completa de ejemplo

Supongamos una mano a `0.30 m` de su posición neutral:

1. La escala completa predeterminada de flexión es `ARM_BEND_FULL_SCALE_M = 0.15 m`.
2. Con una zona muerta de `0.005 m`, el ratio de ejemplo se calcula y se limita a `1.0`; una vez alcanzada la escala completa, no crece más.
3. El ratio positivo se multiplica por el límite fijo positivo de la junta.
4. `numpy.clip()` verifica una última vez todos los límites superiores e inferiores.

La calibración puede reemplazar `0.15 m` por una escala observada, por ejemplo `0.2129 m`, siempre dentro del intervalo permitido entre `1/3` y `3` veces el valor predeterminado. Esto cambia cuándo se alcanza el ratio `1.0`, pero no cambia el límite fijo usado por el paso final.

#### 4. Diagnóstico y saturación combinada

La salida de diagnóstico permite distinguir cada protección:

- `scale_ratio_raw`: razón antes del clamp intermedio.
- `scale_ratio_used`: razón después del clamp intermedio.
- `saturated`: indica que la razón superó su intervalo normalizado.
- `mapped_q`: resultado antes del clip final.
- `sent_q`: resultado después del clip final.
- `final_limit_clipped`: indica si el vector tuvo que recortarse por un límite articular.

También puede existir un límite adicional combinado, como el que mantiene acotada la curvatura diagonal conjunta de `EBH` y `EBV`. Este paso limita ambas juntas como un vector combinado y no sustituye al clip final de `RobotLimits.default()`.

En resumen: **clamping normaliza y satura las entradas intermedias; clipping protege el vector final de configuración frente a los límites articulares y produce `sent_q`**.

### Constantes de sensibilidad y comportamiento: relevancia e influencia

Las constantes de `mapping_math.py` no representan límites del robot. Determinan cómo se interpreta el movimiento XR y cuándo una entrada normalizada alcanza el límite fijo de una junta:

| Constante | Valor por defecto | Influencia sobre el control | Relación con la calibración |
|---|---:|---|---|
| `ARM_BEND_FULL_SCALE_M` | `0.15 m` | Define cuánto movimiento radial de la mano produce flexión máxima. Un valor menor hace que la flexión crezca más rápido; uno mayor exige más movimiento físico. Se aplica a `BR` y `BL`, separados por mano. | Puede reemplazarse con `max_distance_m` observado. El resultado se limita entre `0.05 m` y `0.45 m`, sin cambiar el límite fijo de curvatura. |
| `ARM_INSERTION_FULL_SCALE_M` | `0.25 m` | Define cuánto desplazamiento frontal/retrasado produce el recorrido completo de inserción configurado alrededor de la posición home. Controla velocidad de inserción/retracción de `TR` y `TL`. | Puede reemplazarse con `max_abs_offset_m`. El valor permitido queda entre `0.0833 m` y `0.75 m`, pero el recorrido sigue limitado a 30–70 mm. |
| `DEADZONE_M` | `0.005 m` | Ignora movimientos radiales pequeños de las manos. Al aumentarla se pierden movimientos pequeños deliberadamente; al reducirla aumentan vibraciones o pequeñas deriva pueden generar curvatura. No afecta al cálculo de la cámara. | No es recalibrada por `session_limits.json`; debe ajustarse como configuración fija. |
| `WRIST_DEADZONE_RAD` | `1°` | Ignora giros pequeños de muñeca antes de modificar `RR`/`RL`. Una zona más grande reduce ruido, pero puede retrasar la respuesta inicial. | No participa actualmente en `input_ranges` ni es modificada por la calibración de sesión. |
| `HEAD_BEND_FULL_SCALE_RAD` | `π/4`, 45° | Define cuánto giro/pitch de cabeza alcanza el máximo normalizado de `EBH` y `EBV`. Una escala menor aumenta la sensibilidad angular. | Puede reemplazarse por `EBH.max_abs_delta_rad` o `EBV.max_abs_delta_rad`, dentro de `π/12` y `3π/4`; no modifica los límites virtuales de curvatura. |
| `YAW_FULL_SCALE_RAD` | `π/2`, 90° | Define cuánto roll/angular cambio alcanza el máximo normalizado de `ER`. Es independiente de la escala usada para la flexión del endoscopio. | Puede reemplazarse por `ER.max_abs_delta_rad`, dentro de `π/6` y `3π/2`; no cambia el límite fijo de ER. |
| `ARM_INSERTION_HOME_MM` | `50 mm` | Define el centro visible del recorrido de inserción. Cambiarlo desplaza la posición neutral del instrumento dentro de los límites físicos virtuales disponibles. | No se recalibra desde `session_limits.json`. |
| `ARM_INSERTION_TRAVEL_MM` | `20 mm` | Define la excursión máxima simétrica alrededor de home: con los valores actuales, se espera un intervalo aproximado de 30–70 mm. Cambiarlo modifica directamente el recorrido mecánico virtual representado. | No se recalibra; en los tests y la configuración actual se combina con los límites inferior/superior disponibles. |

La influencia práctica sigue esta cadena:

$$
\text{movimiento XR observado}
\rightarrow
\text{constante predeterminada o escalada por calibración}
\rightarrow
\text{razón normalizada}
\rightarrow
\text{límites fijos de la junta}
\rightarrow
\text{clip final}
$$

Por tanto:

- Cambiar una escala predeterminada altera cuándo se alcanza la salida máxima, es decir, altera la **sensibilidad**.
- Cambiar una zona muerta altera qué movimientos se consideran cero.
- Cambiar home o travel altera directamente la posición o el recorrido representado de la inserción.
- Cambiar un límite de `RobotLimits.default()` altera el máximo/mínimo articular, no la sensibilidad.
- La calibración puede sustituir escalas de sensibilidad, pero no puede ampliar los límites articulares ni una zona muerta.

Estas constantes deben interpretarse junto con `InputCalibration.from_session_file()`: sus valores predeterminados son el punto inicial, mientras `session_limits.json` proporciona el movimiento XR observado en una sesión. El límite final de $1/3$ a $3\times$ evita que la calibración haga el control extremadamente sensible o demasiado lento.

## 7. Límites articulares y calibración de sensibilidad

Los límites articulares son el rango físico de movimiento de cada junta. La calibración de sensibilidad adapta el mapeo a las características y preferencias del usuario, modificando cómo se interpretan los movimientos XR.

### 7.1 Límites articulares

Los límites articulares se definen en `RobotLimits.default()` y se aplican en el clip final. Cada junta tiene un límite inferior y uno superior. Por ejemplo, si `BR` tiene un límite inferior de `0.1` y uno superior de `0.8`, el clip final asegura que:

```text
sent_q[BR] está siempre entre 0.1 y 0.8
```

Estos límites son independientes de la calibración y deben ser siempre respetados.

### 7.2 Calibración de sensibilidad

La calibración de sensibilidad se configura en `session_limits.json`. Este archivo puede contener:

- `max_distance_m`: distancia máxima observada para la flexión de brazo, usada para ajustar `ARM_BEND_FULL_SCALE_M`.
- `max_abs_offset_m`: desplazamiento máximo absoluto observado para la inserción, usado para ajustar `ARM_INSERTION_FULL_SCALE_M`.
- `EBH.max_abs_delta_rad`, `EBV.max_abs_delta_rad`, `ER.max_abs_delta_rad`: límites angulares máximos observados para la cabeza y el endoscopio.

La calibración no puede cambiar los límites articulares, pero sí puede ajustar las escalas de sensibilidad para que coincidan mejor con las capacidades y preferencias del usuario.
