# Revisión de la versión 2 (`Código balancin v2`)

Con este código el robot no puede equilibrar aunque se afinen las ganancias. Hay varios errores de medición y de escala, y mientras existan cualquier valor de Kp o Kd sería un ajuste contra ruido. Los números de línea corresponden a `Código balancin v2`.

## Fallas, de la más grave a la menos grave

| # | Dónde | Qué pasa | Efecto |
|---|---|---|---|
| 1 | l. 10 y `thingsProperties.h` | El sketch incluye `thingProperties.h` y el archivo se llama `thingsProperties.h`. Tampoco está `arduino_secrets.h` (SECRET_SSID, SECRET_OPTIONAL_PASS, SECRET_DEVICE_KEY). | No compila tal como está en el repositorio. |
| 2 | l. 111–117, 281–305 | El lazo supone `dt = 0,005 s`, pero en cada vuelta llama a `ArduinoCloud.update()` e imprime unos 150 caracteres por el puerto serie. A 115200 baudios eso toma unos 13 ms. | El periodo real es de 13 ms o más (≈ 75 Hz) y `dt` está mal por un factor de 2,6 o más: Ki y Kd quedan mal escalados. El polo inestable duplica el ángulo en 40 ms, y con 13 ms por ciclo quedan tres muestras por duplicación. El criterio de diseño del informe es Ts ≤ 5,7 ms. |
| 3 | l. 58–59, 177, 179 | El rango del giroscopio queda en el valor por defecto (±250 °/s, 131 LSB por °/s), pero se divide por 65,5 (escala de ±500). La aceleración usa 4096 LSB/g (escala de ±8 g) con el acelerómetro en ±2 g (16384). | La velocidad angular sale al doble de su valor real. |
| 4 | l. 177–178 | El ángulo del acelerómetro sale de `ax` (inclinación de cabeceo, giro alrededor de Y), pero el filtro integra `gx` (giro alrededor de X). | El giroscopio y el acelerómetro miden ángulos distintos y el filtro los mezcla. Hay que integrar `gy` si la X de la placa apunta hacia adelante. |
| 5 | l. 186–215 | «Velocidad» calculada como `ax/(4096·9,81)·dt·1000`. Eso no es velocidad: es aceleración e incluye la gravedad por la inclinación. El integrador `IVel` no tiene `dt` ni límite. En modo autónomo `vel = 128` satura el integrador de inmediato y fija el ángulo objetivo en +6°. | El lazo externo empuja al robot a caer hacia adelante. Además contradice el informe (sección 5.4 dice que no hay lazo de velocidad). Sin encoders no hay forma de medirla. |
| 6 | l. 34, 243 | Kp = 10 en grados y después `uBal = outAng·255/6`: ≈ 425 PWM por grado. Con 0,6° de error el PWM ya satura. | El control es de dos estados (todo o nada). El modelo pide del orden de 15 PWM por grado. |
| 7 | l. 237 | `eAntAng = DAng;` debería ser `eAntAng = eAng;`. La versión 1 ni siquiera actualizaba la variable. | La derivada es incorrecta apenas Kd > 0. Hoy no se nota porque Kd = 0. |
| 8 | l. 243–265 | No hay zona muerta ni tope de PWM. Con 255 los motores de 3–6 V reciben unos 9 V (LiPo 11,1 V menos 2 V del L298N). El valor de 46 PWM se midió con un Arduino UNO a otra frecuencia. | Correcciones pequeñas no mueven las ruedas y las grandes sobrecargan los motores. Hay que medir la zona muerta de nuevo en el ESP32. |
| 9 | l. 153 | En manual, `eLin = Giro − uGiro` con `kplinea = 1` hace que `uGiro` alterne entre 0 y `Giro` en cada ciclo. | El giro manual vibra. |
| 10 | l. 364 | Línea binaria con umbral fijo de 3500 y `analogRead` dos veces por canal. No hay calibración ni lectura analógica. | Depende de la luz de la sala y la posición se vuelve escalonada. |
| 11 | l. 248, 267 | Caída en 40° (demasiado), `paso = 25` y `caido` declarados sin usar, y se vuelve a energizar solo en cuanto el ángulo baja de 40°. | El robot puede arrancar de golpe cuando alguien lo levanta. |
| 12 | `thingsProperties.h` | Arduino IoT Cloud necesita internet, tiene latencia de cientos de milisegundos y las propiedades de solo lectura con intervalo 0 s publican en cada vuelta. En el laboratorio el Wi-Fi institucional suele no servir para esto. | La app no es utilizable para sintonizar en vivo. |
| 13 | Repositorio | README de dos líneas, archivos sin extensión, `DEVICE_LOGIN_NAME` público. | La pauta (criterio 18) pide README con librerías, versiones e instrucciones. `arduino_secrets.h` debe ir en `.gitignore`. |

## Lo que ya estaba bien

- Pasar los sensores de línea a seis canales en ADC1 (GPIO 36, 39, 34, 35, 32, 33). Los GPIO 13 y 14 de la versión 1 son ADC2 y no leen con el Wi-Fi encendido.
- Probar el puente H y la IMU con sketches separados, y la medida de zona muerta.
- Mantener el filtro complementario y un límite de caída.

## Circuito

No tengo el diagrama nuevo, solo lo que se deduce del código. Los pines en uso son: ENA en GPIO 26 (antes no estaba en la tabla del informe), ENB en 23, IN1–IN4 en 19, 18, 17, 16, e I²C en 21/22. Puntos que conviene revisar en el robot:

- **Voltaje en los motores.** Sin regulador, los motores de 3–6 V reciben la LiPo menos la caída del L298N. El tope de PWM se calcula como 255·6 V/(Vbat − 2 V): 168 con 11,1 V y 145 con 12,6 V. El firmware nuevo usa 150.
- **Regulador de 5 V del L298N.** Alimenta al ESP32 con el Wi-Fi activo (picos de 300 a 500 mA). Si el módulo se calienta mucho o el ESP32 se reinicia al acelerar los motores, esa es la causa más probable. Un capacitor de 470 a 1000 µF en la alimentación de los motores ayuda.
- **Tierra común** entre el L298N y el ESP32.
- La capacidad de la LiPo es de 3000 mAh, como dice el informe.
