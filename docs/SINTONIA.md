# Puesta en marcha y sintonía

Orden pensado para no perder tiempo sintonizando con una medición mala. Cada paso tiene su criterio de éxito antes de pasar al siguiente.

## 0. Antes de empezar

- Cargar `balancin_v3` y conectar el celular a la red **Balancin-USACH** (clave `balancin2026`), página `http://192.168.4.1`.
- Primera vez: ruedas en el aire (robot sobre un soporte) y la app en la sección «Control».
- Guardar una copia del código que funciona antes de cambiar nada (un commit).

## 1. Revisar la medición del ángulo (sin mover motores)

1. Robot sobre la mesa, quieto. El ángulo debe quedar cerca de 0° y estable (ruido de unas décimas de grado).
2. «Calibrar giroscopio» con el robot quieto (2 s).
3. Inclinar el robot **hacia adelante**: el ángulo tiene que subir (positivo). Si baja, cambiar `ANG_SIGN` a −1. Si el ángulo no cambia o cambia al inclinar de lado, cambiar `IMU_ORIENT` (0 a 3 según hacia dónde apunta el eje X o Y de la placa).
4. Girar el robot rápido hacia adelante y devolverlo: el ángulo debe volver a su valor sin quedarse desviado. Si se queda desviado, el giroscopio y el acelerómetro están con ejes distintos.
5. En el texto bajo el gráfico, revisar **bucle ≈ 200 Hz, dt medio ≈ 5000 µs y dt máx < 6500 µs**. Eso reemplaza al `____` de la Tabla 11 y de la Tabla 19 del informe.

## 2. Revisar los motores

1. En «Prueba de motores» subir el PWM del motor izquierdo en positivo: la rueda debe girar **hacia adelante**. Si gira hacia atrás, cambiar `MOTOR_DIR_L`. Lo mismo con el derecho.
2. Subir despacio hasta que la rueda empiece a girar. Anotar ese PWM por rueda (Tabla 14 del informe).
3. En los parámetros, poner la zona muerta (`dzL`, `dzR`) en ≈ 0,75 × ese valor. Compensar el valor completo hace que el robot vibre.
4. `pwmMax` en 150 mientras la batería esté entre 11,1 V y 12,6 V.

## 3. Fijar el ángulo de equilibrio θ0

Este es el ajuste que más pesa. Sin encoders, un error de θ0 se traduce en una aceleración constante y el robot se va andando.

1. Sostener el robot con las dos manos en el punto donde las ruedas no tienden a irse (el centro de masa justo sobre el eje).
2. Apretar «Fijar cero».
3. Después de las primeras pruebas afinar con los botones de ±0,1°: si el robot se va hacia **adelante**, bajar θ0; si se va hacia **atrás**, subirlo.

En la simulación el robot aguanta 30 s si θ0 tiene un error de hasta 0,2°, pero se va desplazando: unos 4 m en esos 30 s con 0,1° de error y más de 9 m con 0,2°. Con 0,3° o más cae por la deriva antes de los 30 s. Por eso conviene hacer las pruebas en un espacio libre y con alguien atento.

## 4. Primera prueba de equilibrio

Valores de partida: **Kp = 16, Ki = 150, Kd = 0,6**, con τ = 0,25 s e `iMax` = 120. Se obtuvieron con el modelo del Anexo II y la simulación (ver más abajo).

1. «Grabar 8 s», «ARMAR», y sostener el robot vertical. Al medio segundo dentro de ±3° arranca solo. Soltar con cuidado, con la otra mano cerca.
2. Qué mirar y qué mover:

| Síntoma | Qué hacer |
|---|---|
| Cae de inmediato sin que las ruedas reaccionen | Revisar signos (paso 2) y subir Kp de a 2. |
| Vibra rápido y las ruedas «chillan» | Bajar Kd de a 0,1. |
| Oscilación lenta y grande (1 a 2 Hz) | Subir Kd de a 0,1 o bajar Ki a 100. |
| Se va andando hacia un lado y cae a los pocos segundos | Ajustar θ0 (paso 3). |
| Se mueve a tirones cerca del equilibrio | Bajar `dzL` y `dzR` en 5. |

3. Cada ensayo: descargar el CSV y guardar una fila en la Tabla 16 del informe (Kp, Ki, Kd, θ0, tiempo en equilibrio). Los ensayos que fallan también sirven: son parte de la sintonización.
4. Regla para decidir si el problema es de hardware: si después de varias horas no sostiene 5 s con θ0 bien ajustado, revisar el torque de los motores, la tensión real en bornes bajo carga y el juego de las ruedas.

## 5. Línea

Solo cuando el equilibrio ya es estable.

1. «Calibrar línea: iniciar», pasar el sensor varias veces sobre la línea y el fondo durante unos 5 s, «terminar». Las barras muestran cada canal.
2. Modo autónomo con `leanCrucero` = 1°, `kpLin` = 10, `kdLin` = 0,5. Si el robot gira hacia el lado contrario al de la línea, cambiar `LINE_SIGN`.
3. Subir `kpLin` hasta que siga con oscilación moderada y agregar `kdLin` para amortiguar. Como no hay encoders, la velocidad depende de `leanCrucero`: subirlo de a 0,25° solo si el robot lo aguanta.

## PID de rumbo

Se sintoniza después de que el equilibrio quede estable, con el robot en modo manual y el giro en 0.

1. Con el robot armado y parado, `ψ` en la app debe quedarse cerca de 0. Si deriva más de ≈ 0,5°/min, repetir «Calibrar giroscopio».
2. Girarlo a mano hacia la derecha: `ψ` debe subir. Si baja, cambiar `YAW_SIGN` a −1.
3. Con `kiH = 0` y `kdH = 0`, subir `kpH` desde 0,5 hasta que corrija sin oscilar. Luego agregar `kdH` (≈ 0,1·kpH) para amortiguar.
4. Dar un giro con el deslizador, grabar y descargar el CSV: columnas `psi` y `psi_ref`. Anotar sobreimpulso, tiempo de subida y tiempo de asentamiento.
5. `kiH` solo si queda un error constante al mantener el rumbo (empezar en 0,5).
6. Si al girar el robot se inclina o cae, bajar `giroMax` o `kpH`: el giro le quita PWM al equilibrio.

Valores de partida: `kpH` 2, `kiH` 0, `kdH` 0,2, `yawRateMax` 60 °/s, `yawLead` 30°. Salen de un modelo de guiñada con el ancho de vía (0,16 m, **medir el real**) y una inercia en Z estimada (1,4×10⁻³ kg·m²). En la simulación con ancho de vía de 0,12 a 0,20 m e inercia entre 0,7 y 3×10⁻³ kg·m², un giro pedido de 40° llega al valor sin caer, con sobreimpulso menor al 1 % y asentamiento al 2 % en ≈ 1,5 s. Es simulación: la fricción de las ruedas con el piso y la zona muerta reales pueden cambiar la respuesta.

## De dónde salen los valores de partida

Modelo del Anexo II: p = 17,4 rad/s, θ̈ = 301·θ − 1903·τ. Con los motores TT a 6 V, un PWM equivale a unos 9,3×10⁻⁴ N·m en el eje, y el Kp mínimo teórico (0,158 N·m/rad) corresponde a ≈ 3 PWM por grado.

En la simulación (`simulacion/`, mismo `control_core.h` del firmware, motor con fuerza contraelectromotriz y fricción, retardo de una muestra, ruido de IMU) un PD sin integral (Kp 7, Kd 0,3) **cae a los 3 s** aunque Kp esté sobre el mínimo teórico: la fuerza contraelectromotriz le quita fuerza al motor a medida que las ruedas aceleran, y sin velocidad medida el ángulo tiene que crecer para compensar. La integral del ángulo hace de realimentación de velocidad y es lo que mantiene el robot arriba. Con Kp 16, Kd 0,6 y Ki 150 se mantiene 20 s con θ0 desajustado en 0,1° (avanzando unos 2 m en ese tiempo). Resultado en `docs/simulacion_balancin.png` (es simulación, no una medición del robot).

La simulación depende de datos de hoja de datos (torque de bloqueo, 200 rpm sin carga) y de una fricción supuesta. Sirve para ordenar los ajustes y descartar valores absurdos, no para predecir el comportamiento exacto.

## Valores para la Tabla 11 del informe

| Parámetro | Valor |
|---|---|
| Periodo de muestreo Ts | 5 ms (200 Hz), tarea FreeRTOS en el núcleo 1 |
| Filtro complementario τ (α) | 0,25 s (α ≈ 0,98) |
| Rango giroscopio / acelerómetro | ±500 °/s / ±2 g |
| Frecuencia del PWM | 10 kHz |
| Límite de PWM | 150 (≈ 5,3 V con 11,1 V, ≈ 6,2 V con 12,6 V) |
| Zona muerta compensada | ≈ 0,75 × PWM de arranque medido (partida: 35) |
| Inclinación máxima de seguridad θmáx | 25° |
| Tiempo máximo sin línea | 400 ms (la referencia de rumbo se congela) |
| Rumbo: Kp / Ki / Kd | 2 PWM/° / 0 / 0,2 PWM/(°/s) (partida) |
| Rumbo: giro máximo manual | 60 °/s |
| Tiempo máximo sin comunicación | 600 ms (deja de avanzar; el equilibrio sigue) |
