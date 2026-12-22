/*
  Robot balancín seguidor de línea — Lab N°2, Fundamentos de Robótica (USACH)
  Versión 3: lazo de equilibrio a 200 Hz con dt medido, app web servida por el ESP32.

  Hardware (según la versión 2 del repositorio):
    ESP32 + MPU6050 (I2C 21/22) + L298N + 2 motorreductores TT + QTR-8A (6 canales en ADC1)
    Motor izq.: IN1=19  IN2=18  ENA=26      Motor der.: IN3=17  IN4=16  ENB=23
    QTR-8A: GPIO 36, 39, 34, 35, 32, 33  (solo ADC1: el ADC2 no funciona con Wi-Fi)

  Librerías (Gestor de librerías):  "MPU6050" de Electronic Cats (o la de Jeff Rowberg, I2Cdev)
  Placa: "ESP32 Dev Module" (paquete esp32 de Espressif, 2.x o 3.x)

  Conexión: el ESP32 crea la red Wi-Fi "Balancin-USACH" (clave "balancin2026").
  Con el celular conectado, abrir  http://192.168.4.1
*/
#include <Wire.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include "control_core.h"
#include "app_html.h"

// ====================== CONFIGURACIÓN DEL MONTAJE ======================
// Orientación de la MPU6050 en el chasis (placa horizontal):
//   0 = eje X hacia adelante   1 = X hacia atrás   2 = eje Y hacia adelante   3 = Y hacia atrás
// Placa montada boca abajo (componentes hacia el suelo):
//   0 = normal
//   1 = volteada sobre el eje X (adelante-atrás si IMU_ORIENT es 0 o 1)
//   2 = volteada sobre el eje Y
// Con la placa boca abajo, az queda negativo con el robot parado; la app debe mostrar ang ≈ 0°, no ±180°.
#define IMU_FLIP     0
#define IMU_ORIENT   0
// Si al inclinar el robot hacia adelante la app muestra ángulo NEGATIVO, cambiar a -1.
#define ANG_SIGN     (-1)
// Si con PWM positivo la rueda gira hacia atrás, cambiar el signo de ese motor.
#define MOTOR_DIR_L  (-1)
#define MOTOR_DIR_R  (-1)
// Si el robot gira hacia el lado contrario al de la línea, cambiar a -1.
#define LINE_SIGN    (+1)
// Si al girar el robot hacia la derecha (sentido horario visto desde arriba) el rumbo ψ de la app baja, cambiar a -1.
#define YAW_SIGN     (+1)

// Pines
static const int M1_IN1 = 19, M1_IN2 = 18, M1_EN = 26;   // motor izquierdo
static const int M2_IN1 = 17, M2_IN2 = 16, M2_EN = 23;   // motor derecho
static const int SIF[6] = {36, 39, 34, 35, 32, 33};      // QTR-8A

static const int   PWM_FREQ = 10000;    // Hz
static const char* AP_SSID  = "Balancin-USACH";
static const char* AP_PASS  = "balancin2026";            // mínimo 8 caracteres

#if configTICK_RATE_HZ < 1000
#error "El tick de FreeRTOS debe ser 1000 Hz para un lazo de 5 ms"
#endif
static const int TS_MS = 5;             // periodo del lazo de control: 200 Hz

// ============================ OBJETOS ==================================
MPU6050 mpu(0x68);
WebServer server(80);
Preferences prefs;
Balancer bal;
LineSensor ln;

// ===================== ESTADO COMPARTIDO (app <-> lazo) ================
volatile bool  g_auto = false;
volatile int   g_av = 0, g_gi = 0;
volatile uint32_t g_lastCtl = 0;
volatile bool  g_stopReq = false, g_armReq = false, g_zeroReq = false, g_gyroCalReq = false;
volatile bool  g_lineCal = false, g_recReq = false;
volatile int   g_testL = 0, g_testR = 0;
volatile uint32_t g_testT = 0;
volatile bool  g_imuOk = false;

// telemetría (escrita por el lazo, leída por el servidor)
volatile float t_ang = 0, t_gyro = 0, t_u = 0, t_ug = 0, t_el = 0, t_psi = 0, t_psiRef = 0;
volatile int   t_pl = 0, t_pr = 0, t_hz = 0;
volatile uint32_t t_dtMax = 0, t_dtMean = 0;
volatile bool  t_found = false;
volatile int   t_ls[6] = {0, 0, 0, 0, 0, 0};

float gyroBias = 0.0f;                 // [°/s] cabeceo
float yawBias  = 0.0f;                 // [°/s] guiñada

// Registro para los gráficos del informe (8 s a 200 Hz)
struct Rec { uint32_t t; uint16_t dt; float ang, gyro, ub, ug, el, psi, psiRef; int16_t pl, pr; };
static const int REC_N = 1600;
static Rec rec[REC_N];
volatile int  recN = 0;
volatile bool recRunning = false;

// ===================== PARÁMETROS EDITABLES / MEMORIA ==================
struct P { const char* k; float* v; float mn, mx; };
static P params[] = {
  {"kp", &bal.g.kp, 0, 300},       {"ki", &bal.g.ki, 0, 2000},      {"kd", &bal.g.kd, 0, 20},
  {"theta0", &bal.g.theta0, -20, 20}, {"tau", &bal.g.tau, 0.05f, 5}, {"iMax", &bal.g.iMax, 0, 255},
  {"pwmMax", &bal.g.pwmMax, 50, 255}, {"dzL", &bal.g.dzL, 0, 120},  {"dzR", &bal.g.dzR, 0, 120},
  {"leanMax", &bal.g.leanMax, 0, 10}, {"giroMax", &bal.g.giroMax, 0, 120},
  {"leanCrucero", &bal.g.leanCrucero, -5, 8}, {"kpLin", &bal.g.kpLin, 0, 200}, {"kdLin", &bal.g.kdLin, 0, 100},
  {"kpH", &bal.g.kpH, 0, 50}, {"kiH", &bal.g.kiH, 0, 50}, {"kdH", &bal.g.kdH, 0, 5},
  {"yawRateMax", &bal.g.yawRateMax, 0, 180}, {"yawLead", &bal.g.yawLead, 5, 90},
};
static const int NP = sizeof(params) / sizeof(params[0]);

static void loadParams() {
  prefs.begin("bal", true);
  for (int i = 0; i < NP; i++) if (prefs.isKey(params[i].k)) *params[i].v = prefs.getFloat(params[i].k, *params[i].v);
  prefs.end();
}
static void saveParams() {
  prefs.begin("bal", false);
  for (int i = 0; i < NP; i++) prefs.putFloat(params[i].k, *params[i].v);
  prefs.end();
}

// ============================ MOTORES ==================================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch) ledcAttach(pin, PWM_FREQ, 8)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(pin, duty)
#else
  #define PWM_ATTACH(pin, ch) do { ledcSetup(ch, PWM_FREQ, 8); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(ch, duty)
#endif

static void motorWrite(int ch, int pwm) {
  const int in1 = ch == 0 ? M1_IN1 : M2_IN1, in2 = ch == 0 ? M1_IN2 : M2_IN2, en = ch == 0 ? M1_EN : M2_EN;
  pwm *= (ch == 0 ? MOTOR_DIR_L : MOTOR_DIR_R);
  int a = pwm < 0 ? -pwm : pwm; if (a > 255) a = 255;
  if (pwm > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (pwm < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else              { digitalWrite(in1, LOW);  digitalWrite(in2, LOW); }
  PWM_WRITE(en, ch, a);
}

// ============================== IMU ====================================
static inline void imuAngles(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz,
                             float &acc, float &gyr, float &yaw) {
  const float r2d = 57.29578f;
#if IMU_FLIP == 1          // 180° sobre X: se invierten Y y Z
  ay = -ay; az = -az; gy = -gy; gz = -gz;
#elif IMU_FLIP == 2        // 180° sobre Y: se invierten X y Z
  ax = -ax; az = -az; gx = -gx; gz = -gz;
#endif
  // Guiñada: con la placa horizontal el eje Z apunta hacia arriba en las cuatro orientaciones.
  // Positivo = giro hacia la derecha (horario visto desde arriba) = -gz.
  yaw = -gz / 65.5f * YAW_SIGN;
#if IMU_ORIENT == 0
  acc = atan2f(-(float)ax, (float)az) * r2d;  gyr =  gy / 65.5f;
#elif IMU_ORIENT == 1
  acc = atan2f( (float)ax, (float)az) * r2d;  gyr = -gy / 65.5f;
#elif IMU_ORIENT == 2
  acc = atan2f(-(float)ay, (float)az) * r2d;  gyr = -gx / 65.5f;
#else
  acc = atan2f( (float)ay, (float)az) * r2d;  gyr =  gx / 65.5f;
#endif
  acc *= ANG_SIGN; gyr *= ANG_SIGN;
}

static bool readImu(float &acc, float &gyr, float &yaw) {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  if (ax == 0 && ay == 0 && az == 0) return false;     // el bus no respondió
  imuAngles(ax, ay, az, gx, gy, gz, acc, gyr, yaw);
  return true;
}

// ======================= LAZO DE CONTROL (200 Hz) ======================
static void controlTask(void *) {
  TickType_t last = xTaskGetTickCount();
  uint32_t tPrev = micros(), tWin = millis();
  uint32_t nWin = 0, sumDt = 0, maxDt = 0;
  int cyc = 0, gcN = 0; float gcSum = 0, gcSumY = 0;
  uint32_t lastSeen = millis();

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(TS_MS));
    uint32_t now = micros();
    uint32_t dtUs = now - tPrev; tPrev = now;
    float dt = dtUs * 1e-6f;
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.05f) dt = 0.05f;

    // ---- estadísticas del periodo ----
    nWin++; sumDt += dtUs; if (dtUs > maxDt) maxDt = dtUs;
    if (millis() - tWin >= 1000) {
      t_hz = nWin; t_dtMean = sumDt / nWin; t_dtMax = maxDt;
      nWin = 0; sumDt = 0; maxDt = 0; tWin = millis();
    }

    // ---- sensado ----
    float acc, gyr, yaw;
    bool ok = readImu(acc, gyr, yaw);
    g_imuOk = ok;
    if (!ok) { bal.disarm(); motorWrite(0, 0); motorWrite(1, 0); continue; }

    // calibración de giroscopio (robot quieto)
    if (g_gyroCalReq) {
      if (gcN == 0) { gcSum = 0; gcSumY = 0; }
      gcSum += gyr; gcSumY += yaw; gcN++;           // lectura cruda, sin sesgo restado
      if (gcN >= 400) { gyroBias = gcSum / gcN; yawBias = gcSumY / gcN; gcN = 0; g_gyroCalReq = false; }
      motorWrite(0, 0); motorWrite(1, 0);
      continue;
    }
    gyr -= gyroBias;
    yaw -= yawBias;

    // ---- órdenes desde la app ----
    if (g_stopReq) { bal.disarm(); g_stopReq = false; g_auto = false; }
    if (g_armReq)  { bal.requestArm(); g_armReq = false; }
    if (g_zeroReq) { bal.g.theta0 = bal.ang; g_zeroReq = false; }
    uint32_t ms = millis();

    // ---- sensor de línea (a 100 Hz) ----
    if ((cyc++ & 1) == 0) {
      int raw[6];
      for (int i = 0; i < 6; i++) raw[i] = analogRead(SIF[i]);
      if (g_lineCal) ln.feedCal(raw);
      ln.read(raw, dt * 2);
      for (int i = 0; i < 6; i++) {
        int span = ln.mx[i] - ln.mn[i];
        int v = span > 100 ? (raw[i] - ln.mn[i]) * 1000 / span : 0;
        t_ls[i] = v < 0 ? 0 : (v > 1000 ? 1000 : v);
      }
      t_found = ln.found; t_el = ln.err;
      if (ln.found) lastSeen = ms;
    }

    // ---- referencias según el modo ----
    // El rumbo siempre se mantiene: con yawRefRate = 0 el robot conserva su dirección.
    //  - manual: el giro de la app pide una velocidad de guiñada
    //  - autónomo: el error de línea pide la velocidad de guiñada (lazo externo del rumbo)
    float thetaRef = 0, yawRefRate = 0;
    if (g_auto) {
      bool lost = (ms - lastSeen) > 400;
      thetaRef   = lost ? 0.0f : bal.g.leanCrucero;
      yawRefRate = lost ? 0.0f : LINE_SIGN * ln.turn(bal.g.kpLin, bal.g.kdLin);
    } else {
      if (ms - g_lastCtl > 600) { g_av = 0; g_gi = 0; }     // sin señal de la app: sin movimiento
      thetaRef   = g_av * 0.01f * bal.g.leanMax;
      yawRefRate = g_gi * 0.01f * bal.g.yawRateMax;
    }

    // ---- equilibrio ----
    int pl, pr;
    bal.step(acc, gyr, yaw, dt, thetaRef, yawRefRate, pl, pr);

    if (bal.state == Balancer::DESARMADO && (ms - g_testT) < 400) { pl = g_testL; pr = g_testR; }   // prueba de motores
    motorWrite(0, pl); motorWrite(1, pr);

    // ---- telemetría y registro ----
    t_ang = bal.th; t_gyro = gyr; t_u = bal.uBal; t_ug = bal.uGiro; t_pl = pl; t_pr = pr;
    t_psi = bal.psi; t_psiRef = bal.psiRef;
    if (g_recReq) { recN = 0; recRunning = true; g_recReq = false; }
    #define REC_DIV 4   // 1 = 200 Hz (8 s); 4 = 50 Hz (32 s)
    if (recRunning) {
      static uint8_t dec = 0;
      if ((dec++ % REC_DIV) == 0) {
        if (recN < REC_N) {
          rec[recN] = { ms, (uint16_t)dtUs, (float)t_ang, (float)t_gyro, (float)t_u, (float)t_ug, (float)t_el,
                        (float)t_psi, (float)t_psiRef, (int16_t)pl, (int16_t)pr };
          recN++;
        }
        else recRunning = false;
      }
    }
  }
}
// ============================ SERVIDOR =================================
static void sendJson(const char *s) { server.sendHeader("Cache-Control", "no-store"); server.send(200, "application/json", s); }

static void hRoot() { server.send_P(200, "text/html; charset=utf-8", APP_HTML); }

static void hTele() {
  char b[480];
  snprintf(b, sizeof(b),
    "{\"st\":%d,\"au\":%d,\"imu\":%d,\"a\":%.3f,\"g\":%.2f,\"u\":%.1f,\"ug\":%.1f,\"e\":%.3f,\"f\":%d,"
    "\"ps\":%.2f,\"pf\":%.2f,"
    "\"hz\":%d,\"dm\":%lu,\"dd\":%lu,\"pl\":%d,\"pr\":%d,\"rc\":%d,\"rn\":%d,\"ls\":[%d,%d,%d,%d,%d,%d]}",
    bal.state, g_auto ? 1 : 0, g_imuOk ? 1 : 0, (float)t_ang, (float)t_gyro, (float)t_u, (float)t_ug, (float)t_el,
    t_found ? 1 : 0, (float)t_psi, (float)t_psiRef, (int)t_hz, (unsigned long)t_dtMax, (unsigned long)t_dtMean, (int)t_pl, (int)t_pr,
    recRunning ? 1 : 0, (int)recN, (int)t_ls[0], (int)t_ls[1], (int)t_ls[2], (int)t_ls[3], (int)t_ls[4], (int)t_ls[5]);
  sendJson(b);
}

static void hParams() {
  String s = "{";
  for (int i = 0; i < NP; i++) { s += "\""; s += params[i].k; s += "\":"; s += String(*params[i].v, 4); if (i < NP - 1) s += ","; }
  s += "}";
  sendJson(s.c_str());
}

static void hSet() {
  for (int i = 0; i < NP; i++) {
    if (!server.hasArg(params[i].k)) continue;
    float v = server.arg(params[i].k).toFloat();
    if (v < params[i].mn) v = params[i].mn;
    if (v > params[i].mx) v = params[i].mx;
    *params[i].v = v;
  }
  sendJson("{\"ok\":1}");
}

static void hCtl() {                         // latido + avance/giro del modo manual
  if (server.hasArg("av")) g_av = constrain(server.arg("av").toInt(), -100, 100);
  if (server.hasArg("gi")) g_gi = constrain(server.arg("gi").toInt(), -100, 100);
  g_lastCtl = millis();
  sendJson("{\"ok\":1}");
}

static void hCmd() {
  String c = server.arg("c");
  if      (c == "stop")    { g_stopReq = true; g_av = g_gi = 0; g_testL = g_testR = 0; motorWrite(0, 0); motorWrite(1, 0); }
  else if (c == "arm")     g_armReq = true;
  else if (c == "disarm")  g_stopReq = true;
  else if (c == "auto")    { g_auto = true;  g_av = g_gi = 0; }
  else if (c == "manual")  { g_auto = false; g_av = g_gi = 0; }
  else if (c == "zero")    g_zeroReq = true;
  else if (c == "gyrocal") { if (bal.state == Balancer::DESARMADO) g_gyroCalReq = true; }
  else if (c == "linecal1"){ ln.resetCal(); g_lineCal = true; }
  else if (c == "linecal0") g_lineCal = false;
  else if (c == "rec")     g_recReq = true;
  else if (c == "save")    saveParams();
  sendJson("{\"ok\":1}");
}

static void hMotorTest() {
  if (bal.state != Balancer::DESARMADO) { sendJson("{\"ok\":0}"); return; }
  g_testL = constrain(server.arg("l").toInt(), -255, 255);
  g_testR = constrain(server.arg("r").toInt(), -255, 255);
  g_testT = millis();
  sendJson("{\"ok\":1}");
}

static void hLog() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent("t_ms,dt_us,ang,gyro,u_bal,u_giro,e_linea,psi,psi_ref,pwmL,pwmR\n");
  char b[140];
  int n = recN;
  for (int i = 0; i < n; i++) {
    const Rec &r = rec[i];
    snprintf(b, sizeof(b), "%lu,%u,%.3f,%.2f,%.1f,%.1f,%.3f,%.2f,%.2f,%d,%d\n",
             (unsigned long)r.t, r.dt, r.ang, r.gyro, r.ub, r.ug, r.el, r.psi, r.psiRef, r.pl, r.pr);
    server.sendContent(b);
  }
  server.sendContent("");
}

// ============================== SETUP ==================================
void setup() {
  Serial.begin(115200);
  pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT); pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  PWM_ATTACH(M1_EN, 0); PWM_ATTACH(M2_EN, 1);
  motorWrite(0, 0); motorWrite(1, 0);

  Wire.begin(21, 22);
  Wire.setClock(400000);
  mpu.initialize();
  mpu.setFullScaleGyroRange(1);          // ±500 °/s  -> 65,5 LSB/(°/s)
  mpu.setFullScaleAccelRange(0);         // ±2 g      -> 16384 LSB/g
  mpu.setDLPFMode(2);                    // filtro pasa bajos ~98 Hz (retardo ≈ 3 ms)
  mpu.setXGyroOffset(-9);
mpu.setYGyroOffset(48);
mpu.setZGyroOffset(-8);

mpu.setXAccelOffset(-5238);
mpu.setYAccelOffset(-877); mpu.setZAccelOffset(7016);
  Serial.println(mpu.testConnection() ? "MPU6050 OK" : "MPU6050 SIN RESPUESTA");


  analogReadResolution(12);
  ln.resetCal();
  loadParams();

  // sesgo del giroscopio con el robot quieto (≈1 s)
  delay(500);
  float s = 0, sy = 0; int n = 0;
  for (int i = 0; i < 400; i++) { float a, g, y; if (readImu(a, g, y)) { s += g; sy += y; n++; } delay(2); }
  gyroBias = n ? s / n : 0;
  yawBias  = n ? sy / n : 0;
  Serial.printf("Sesgo del giroscopio: cabeceo %.3f °/s, guiñada %.3f °/s\n", gyroBias, yawBias);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  Serial.print("Red: "); Serial.print(AP_SSID); Serial.print("  IP: "); Serial.println(WiFi.softAPIP());

  server.on("/", hRoot);
  server.on("/t", hTele);
  server.on("/p", hParams);
  server.on("/set", hSet);
  server.on("/ctl", hCtl);
  server.on("/c", hCmd);
  server.on("/mt", hMotorTest);
  server.on("/log", hLog);
  server.begin();

  // el lazo de control corre en el núcleo 1 con prioridad alta; el Wi-Fi vive en el núcleo 0
  xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, 5, nullptr, 1);
}

void loop() {
  server.handleClient();
  static uint32_t t0 = 0;
  if (millis() - t0 > 2000) {            // una línea cada 2 s, nunca dentro del lazo de control
    t0 = millis();
    Serial.printf("est=%d ang=%.2f hz=%d dtmax=%luus\n", bal.state, (float)t_ang, (int)t_hz, (unsigned long)t_dtMax);
  }
  delay(2);
}
