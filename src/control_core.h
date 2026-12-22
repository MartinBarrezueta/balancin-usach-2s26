// control_core.h
// Lógica de control del balancín, sin dependencias de Arduino.
// Se usa tal cual en el ESP32 y en el simulador del PC (host/sim.cpp).
//
// Convención de signos (se verifica en la app, sección "Calibración"):
//   ángulo > 0  = robot inclinado hacia adelante
//   PWM    > 0  = ruedas girando hacia adelante
// Con esa convención, un ángulo positivo pide PWM positivo (las ruedas
// "van a buscar" el centro de masa).
#pragma once
#include <math.h>

struct Gains {
  // --- equilibrio ---
  float kp = 16.0f;       // PWM por grado
  float ki = 150.0f;      // PWM por (grado·s). Sin encoders, la integral hace de realimentación de velocidad
  float kd = 0.60f;       // PWM por (grado/s), sobre la velocidad angular del giroscopio
  float theta0 = 0.0f;    // ángulo de equilibrio estático [°]
  float tau = 0.25f;      // constante de tiempo del filtro complementario [s]
  float iMax = 120.0f;    // tope del término integral [PWM]
  // --- actuadores ---
  float pwmMax = 150.0f;  // tope de PWM: 255·6 V/(Vbat−2 V); con la LiPo recién cargada (12,6 V) ≈ 145
  float dzL = 35.0f;      // compensación de zona muerta izquierda [PWM] (≈ 0,75 × PWM de arranque)
  float dzR = 35.0f;      // compensación de zona muerta derecha   [PWM]
  // --- movimiento ---
  float leanMax = 4.0f;       // inclinación pedida con avance = 100 [°]
  float giroMax = 40.0f;      // máximo PWM diferencial de giro
  float leanCrucero = 1.0f;   // inclinación en modo autónomo [°]
  // --- rumbo (heading): lazo externo que actúa en forma diferencial sobre las ruedas ---
  float kpH = 2.0f;           // PWM por grado de error de rumbo
  float kiH = 0.0f;           // PWM por (grado·s)
  float kdH = 0.20f;          // PWM por (grado/s), sobre la velocidad de guiñada del giroscopio
  float yawRateMax = 60.0f;   // velocidad de giro pedida con giro = 100 en modo manual [°/s]
  float yawLead = 30.0f;      // máximo adelanto de la referencia respecto del rumbo real [°]
  // --- línea: el error de línea mueve la referencia de rumbo ---
  float kpLin = 20.0f;    // °/s de giro pedido por canal de error
  float kdLin = 1.0f;     // °/s por (canal/s)
};

struct Balancer {
  Gains g;
  enum State { DESARMADO = 0, ARMANDO = 1, MARCHA = 2, CAIDO = 3 };

  float ang = 0.0f;       // ángulo filtrado [°] (sin restar theta0)
  float th = 0.0f;        // ángulo corregido (ang - theta0)
  float integ = 0.0f;
  float refS = 0.0f;      // referencia de inclinación con rampa
  float uBal = 0.0f, uGiro = 0.0f;
  float psi = 0.0f, psiRef = 0.0f;   // rumbo medido y su referencia [°] (positivo = a la derecha)
  float iH = 0.0f;                   // integral del lazo de rumbo
  int   state = DESARMADO;
  float tArm = 0.0f;
  bool  armReq = false;
  bool  inited = false;

  static constexpr float FALL_DEG = 25.0f;   // corte de motores
  static constexpr float ARM_DEG  = 3.0f;    // banda para armar
  static constexpr float ARM_TIME = 0.5f;    // [s] en la banda antes de arrancar
  static constexpr float REF_SLEW = 15.0f;   // [°/s] rampa de la referencia

  void requestArm() { armReq = true; }
  void disarm() { state = DESARMADO; armReq = false; integ = 0; uBal = uGiro = 0; refS = 0; psi = psiRef = iH = 0; }

  static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

  // Compensación de zona muerta con entrada suave (evita saltos de 46 PWM alrededor de 0).
  int comp(float u, float dz) const {
    float a = fabsf(u);
    if (a < 0.01f) return 0;
    float soft = a / 5.0f; if (soft > 1.0f) soft = 1.0f;
    float out = a + dz * soft;
    if (out > g.pwmMax) out = g.pwmMax;
    return (int)lroundf(copysignf(out, u));
  }

  // Un paso del lazo.
  //  acc, gyro  : ángulo del acelerómetro [°] y velocidad angular de cabeceo [°/s] (mismo signo)
  //  yawRate    : velocidad de guiñada [°/s], positiva hacia la derecha
  //  thetaRef   : inclinación pedida [°]
  //  yawRefRate : velocidad de giro pedida [°/s] (mueve la referencia de rumbo; 0 = mantener rumbo)
  void step(float acc, float gyro, float yawRate, float dt, float thetaRef, float yawRefRate,
            int &pwmL, int &pwmR) {
    if (!inited) { ang = acc; inited = true; }
    float a = g.tau / (g.tau + dt);
    ang = a * (ang + gyro * dt) + (1.0f - a) * acc;
    th = ang - g.theta0;

    pwmL = pwmR = 0; uBal = uGiro = 0;

    if (state == DESARMADO) {
      refS = 0; integ = 0; psi = psiRef = iH = 0;
      if (armReq) { state = ARMANDO; tArm = 0; armReq = false; }
      return;
    }
    if (state == ARMANDO) {
      if (fabsf(th) < ARM_DEG) tArm += dt; else tArm = 0;
      if (tArm >= ARM_TIME) { state = MARCHA; integ = 0; refS = 0; psi = psiRef = iH = 0; }
      return;
    }
    if (state == CAIDO) return;

    // --- MARCHA ---
    if (fabsf(th) > FALL_DEG) { state = CAIDO; integ = 0; psi = psiRef = iH = 0; return; }

    float dRef = clampf(thetaRef - refS, -REF_SLEW * dt, REF_SLEW * dt);
    refS += dRef;

    float e = th - refS;
    float P = g.kp * e;
    float D = g.kd * gyro;
    integ = clampf(integ + g.ki * e * dt, -g.iMax, g.iMax);
    float u = P + integ + D;
    if (fabsf(u) > g.pwmMax) {                       // anti-windup: no integrar saturado
      if ((u > 0 && e > 0) || (u < 0 && e < 0)) integ -= g.ki * e * dt;
      u = clampf(u, -g.pwmMax, g.pwmMax);
    }
    uBal = u;

    // --- rumbo: PID con derivada del giroscopio; su salida es diferencial (+izq, −der) ---
    psi    += yawRate * dt;
    psiRef += yawRefRate * dt;
    psiRef  = clampf(psiRef, psi - g.yawLead, psi + g.yawLead);   // evita acumular referencia que no se alcanza
    float eH = psiRef - psi;
    float avail = g.pwmMax - fabsf(uBal); if (avail < 0) avail = 0;
    float lim = g.giroMax < avail ? g.giroMax : avail;            // el equilibrio tiene prioridad
    iH = clampf(iH + g.kiH * eH * dt, -10.0f, 10.0f);
    float uH = g.kpH * eH + iH - g.kdH * yawRate;
    if (fabsf(uH) > lim) {
      if ((uH > 0 && eH > 0) || (uH < 0 && eH < 0)) iH -= g.kiH * eH * dt;   // anti-windup
      uH = clampf(uH, -lim, lim);
    }
    uGiro = uH;

    pwmL = comp(uBal + uGiro, g.dzL);
    pwmR = comp(uBal - uGiro, g.dzR);
  }
};

// ---------- Sensor de línea (6 canales) ----------
struct LineSensor {
  static const int N = 6;
  int mn[N], mx[N];
  float pos = 0.0f;     // posición de la línea: 0 .. N-1
  float err = 0.0f;     // pos - (N-1)/2, en canales
  float lastErr = 0.0f, dErr = 0.0f;
  bool  found = false;

  void resetCal() { for (int i = 0; i < N; i++) { mn[i] = 4095; mx[i] = 0; } }
  void feedCal(const int *raw) {
    for (int i = 0; i < N; i++) { if (raw[i] < mn[i]) mn[i] = raw[i]; if (raw[i] > mx[i]) mx[i] = raw[i]; }
  }
  // QTR-8A: más oscuro = mayor tensión de salida = valor ADC mayor.
  void read(const int *raw, float dt) {
    float s = 0, sw = 0;
    for (int i = 0; i < N; i++) {
      float span = (float)(mx[i] - mn[i]);
      float v = span > 100 ? (float)(raw[i] - mn[i]) / span : 0.0f;
      if (v < 0) v = 0;
      if (v > 1) v = 1;
      s += v; sw += v * (float)i;
    }
    found = s > 0.5f;                 // hay línea bajo el arreglo
    if (found) {
      pos = sw / s;
      float e = pos - (N - 1) * 0.5f;
      float d = (e - lastErr) / dt;
      dErr = 0.8f * dErr + 0.2f * d;  // derivada filtrada
      lastErr = err = e;
    }
  }
  float turn(float kp, float kd) const { return kp * err + kd * dErr; }
};
