# Balancín seguidor de línea · USACH 2S-2026

Robot de dos ruedas que se mantiene en equilibrio con un PID y sigue una línea negra. Laboratorio N°2 de Fundamentos de Robótica (USACH).

## Qué hay en el repositorio

| Carpeta | Contenido |
|---|---|
| `balancin_v3/` | Firmware actual para el ESP32 (`balancin_v3.ino`), lógica de control (`control_core.h`) y la página de la app (`app_html.h`). |
| `simulacion/` | Simulador del robot en C++ que usa el mismo `control_core.h` del firmware, y pruebas del núcleo de control. |
| `docs/` | `REVISION_V2.md` (fallas de la versión anterior), `SINTONIA.md` (puesta en marcha y sintonía) y la figura de la simulación. |
| `IMU/`, `Puente H/` | Sketches de prueba de la versión anterior (calibración de la MPU6050 y zona muerta de los motores). |

## Hardware

ESP32 DevKit, MPU6050 (I²C en GPIO 21/22), módulo L298N, dos motorreductores TT 48:1, arreglo QTR-8A (se usan 6 canales, todos en ADC1: GPIO 36, 39, 34, 35, 32, 33) y LiPo 3S de 3000 mAh sin regulador. El 5 V del L298N alimenta el pin VIN del ESP32.

| Señal | Pin |
|---|---|
| Motor izquierdo IN1 / IN2 / ENA | 19 / 18 / 26 |
| Motor derecho IN3 / IN4 / ENB | 17 / 16 / 23 |
| SDA / SCL | 21 / 22 |

## Librerías y herramientas

- Arduino IDE 2.x con el paquete **esp32 de Espressif** (2.x o 3.x), placa *ESP32 Dev Module*.
- Librería **MPU6050** (Electronic Cats, o la de Jeff Rowberg con I2Cdev).
- `WiFi`, `WebServer` y `Preferences` vienen con el paquete del ESP32. No hace falta internet ni cuenta en ninguna nube.

## Cómo usarlo

1. Abrir la carpeta `balancin_v3/` en el Arduino IDE (el nombre de la carpeta debe coincidir con el del `.ino`) y cargar el sketch.
2. Revisar al comienzo del `.ino` las cuatro opciones de montaje: `IMU_ORIENT`, `ANG_SIGN`, `MOTOR_DIR_L/R` y `LINE_SIGN`.
3. Conectar el celular a la red **Balancin-USACH** (clave `balancin2026`) y abrir `http://192.168.4.1`.
4. Seguir `docs/SINTONIA.md`.

## La app

Página web que sirve el propio ESP32. Permite armar y desarmar, elegir modo manual o autónomo, mover el robot (avance y giro), parada de emergencia, cambiar Kp, Ki, Kd y demás parámetros sin recargar el programa, calibrar la IMU y la línea, probar cada motor y grabar 8 s de datos para descargarlos en CSV.

Protocolo: HTTP con respuestas JSON, la página consulta `/t` cada 100 ms.

| Ruta | Función |
|---|---|
| `/t` | Telemetría: estado, ángulo, velocidad angular, salida del PID, error de línea, frecuencia del lazo, dt medio y máximo, PWM de cada rueda, canales del QTR. |
| `/p`, `/set?kp=…` | Leer y cambiar parámetros. |
| `/ctl?av=…&gi=…` | Avance y giro del modo manual (también sirve de latido: sin mensajes por 600 ms, el robot deja de avanzar). |
| `/c?c=…` | Comandos: `arm`, `disarm`, `stop`, `auto`, `manual`, `zero`, `gyrocal`, `linecal1`, `linecal0`, `rec`, `save`. |
| `/mt?l=…&r=…` | Prueba de motores, solo con el robot desarmado. |
| `/log` | CSV de la última grabación. |

## Estructura del control

- Lazo de equilibrio a 200 Hz en una tarea de FreeRTOS fijada al núcleo 1, con `dt` medido en cada ciclo. El Wi-Fi corre en el otro núcleo.
- Ángulo con filtro complementario (τ = 0,25 s). La derivada usa la velocidad angular del giroscopio.
- Lazo de rumbo (PID de guiñada), pedido por el curso: lazo externo que integra la velocidad de guiñada del giroscopio (eje Z, con su propio sesgo calibrado) para obtener el rumbo ψ y suma/resta un PWM diferencial a las ruedas. El equilibrio tiene prioridad: el giro solo usa el PWM que sobra (`pwmMax − |uBal|`) y nunca pasa de `giroMax`. La derivada usa la velocidad de guiñada medida. Con el giro en 0 el robot mantiene su dirección.
- Cascada en modo autónomo: error de línea → velocidad de giro pedida (`kpLin`, `kdLin`, en °/s) → referencia de rumbo → PID de rumbo → diferencial. Si se pierde la línea, la referencia de rumbo se congela.
- En modo manual el deslizador de giro pide una velocidad de guiñada (hasta `yawRateMax`).
- Sin lazo de velocidad: el robot no tiene encoders.
- Seguridad: arranca desarmado, se arma solo con el robot vertical, corta los motores si se inclina más de 25°.

## Simulación y pruebas

```
cd simulacion
g++ -O2 -std=c++11 -o test_core test_core.cpp && ./test_core
g++ -O2 -std=c++17 -o sim sim.cpp && ./sim one 16 0.6 150 3 3 40   # último número: giro pedido en °/s durante 1 s, a los 6 s
```

Los argumentos de `sim one` son Kp, Kd, Ki, inclinación inicial (°) y empujón (°). Variables de entorno opcionales: `T` (duración), `TH0E` (error de θ0), `DZ`, `DZT`, `KRS`, `PWMMAX`.

La simulación usa los datos del robot (masa 619,9 g, l = 72,7 mm, I_O = 4,21×10⁻³ kg·m², r = 34 mm) y de la hoja de datos del motor. No reemplaza el ensayo en el robot real.
