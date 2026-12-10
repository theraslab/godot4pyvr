# Test Without VR

## Index

- [Run the input listener](#run-the-input-listener)
- [Run the mock scene](#run-the-mock-scene)
- [Qué contiene el mock input](#qué-contiene-el-mock-input)
- [Limitaciones del mock actual](#limitaciones-del-mock-actual)

Use the mock input scene to verify the UDP input path without a headset.

## Qué contiene el mock input

`mock_input.tscn` carga el script `mock_input.gd`. La escena desactiva el sistema XR real con `get_viewport().use_xr = false` y envía un paquete UDP simulando el payload esperado por el runner de STRAS.

El comportamiento actual es deliberadamente simple:

- El destino se obtiene de `NetworkConstants.LOOPBACK_HOST` y `NetworkConstants.INPUT_PORT`, normalmente localhost y puerto `9000`.
- Ambos mandos se declaran conectados.
- Las posiciones de ambos mandos empiezan en `(0, 0, 0)`.
- La orientación neutra usa el cuaternión `(0, 0, 0, 1)`.
- La cámara empieza en `(0, 0, 0)` con `yaw = 0`.
- Los sticks y botones se inicializan en el estado neutro.
- Después de `ACTIVATION_DELAY_SECONDS = 1.0`, el mando derecho activa `grip = 1.0` y `primary.y = 1.0`.
- Antes de la activación, `right.grip = 0.0` y `right.primary.y = 0.5`.

Cada cuadro enviado tiene esta estructura:

```json
{
  "v": 1,
  "seq": 0,
  "left": {},
  "right": {},
  "camera": {
    "position": {"x": 0.0, "y": 0.0, "z": 0.0},
    "yaw": 0.0
  },
  "dt": 0.016
}
```

`seq` aumenta una unidad por paquete. `dt` contiene el tiempo transcurrido desde el último frame de Godot. El campo `v` identifica la versión del protocolo compartida con el receptor Python.

Los mandos incluyen al menos:

- `connected`
- `position`
- `orientation`
- `trigger`
- `grip`
- `primary`
- `secondary`
- `buttons`

Por esta razón, `mock_input.gd` puede seguir la misma ruta UDP que una captura XR real y permite probar validación, secuencias, decodificación, listener y futura integración sin requerir un headset.

## Limitaciones del mock actual

El mock no simula movimiento de manos o cabeza: las posiciones permanecen siempre en cero y solamente cambia el estado activado del mando derecho después de un segundo. Tampoco genera rotaciones, movimiento continuo, stick secundario o pulsaciones dinámicas; los objetos se construyen con valores fijos en cada `_process`.

Por tanto, sirve para:

- comprobar conectividad UDP;
- observar secuencias crecientes;
- verificar que el receptor acepta el formato;
- probar eventos simples de entrada como grip o botón primario;
- mantener la escena de pruebas independiente del XR hardware.

No sustituye una sesión de calibración completa, ya que no produce las excursiones de movimiento necesarias para registrar `max_distance_m`, `max_abs_offset_m` o `max_abs_delta_rad` con variedad.

## Run the input listener

In Terminal 1:

```bash
cd /path/to/godot4pyvr
conda activate pyvr
python -m robot_control.stras.input.transport_and_validation.input_server
```

## Run the mock scene

In Godot, open `mock_input.tscn` and run it with **F6**.

A working connection shows increasing frame sequences and `R.grip=1.0` in the listener terminal.

> Do not run this listener while `stras_vr_simulator` is using port `9000`.
