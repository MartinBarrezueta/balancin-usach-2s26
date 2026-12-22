// Simulador del balancín con el MISMO control_core.h del firmware.
// Planta: péndulo invertido sobre ruedas (no lineal) + guiñada + dos motores DC con fuerza contraelectromotriz,
// fricción de arranque (zona muerta), caída de tensión del L298N, retardo de una muestra y ruido de IMU.
//
// Uso:  ./sim one KP KD KI [inclinación inicial °] [empujón °] [giro pedido °]
// Variables de entorno opcionales: T (s), TH0E (error de θ0, °), DZ (compensación), DZT (zona muerta real, PWM),
//                                  KRS (escala del par del motor), PWMMAX, IMAX, KPH, KIH, KDH, TRACK, IZ
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <random>
#include "../balancin_v3/control_core.h"

static double envd(const char* k, double d) { const char* v = getenv(k); return v ? atof(v) : d; }

struct Plant {
  // Datos del Anexo II
  double Meq = 0.740, Mb = 0.6199, L = 0.07274, IO = 4.209e-3, r = 0.034, g = 9.81;
  double Vbat = 11.1, Vdrop = 2.0;
  double KR = 0.0785 / 6.0;                        // N·m/V por motor (bloqueo 0,8 kg·cm a 6 V)
  double Ke = 6.0 / (200.0 * 2 * M_PI / 60);       // V·s/rad (200 rpm sin carga a 6 V)
  double dzPWM = 46.0, fkin = 0.6;                 // zona muerta estática y fricción cinética relativa
  // Guiñada (ESTIMADOS: medir el ancho de vía y calcular Iz con la Tabla 13)
  double b = 0.16, Iz = 1.4e-3, cyaw = 2e-3;
  // estado: x, xd, th, thd, psi, psid
  double s[6] = {0, 0, 0, 0, 0, 0};

  double tf() const { return KR * (dzPWM / 255.0 * (Vbat - Vdrop)); }
  double wheelTorque(double pwm, double wrel) const {
    double V = pwm / 255.0 * (Vbat - Vdrop);
    double tel = KR * (V - Ke * wrel);
    if (fabs(wrel) < 1e-3) return copysign(fmax(fabs(tel) - tf(), 0.0), tel);
    return tel - tf() * fkin * (wrel > 0 ? 1 : -1);
  }
  void deriv(const double* q, double pL, double pR, double* o) const {
    double xd = q[1], th = q[2], thd = q[3], psid = q[5];
    double wL = (xd + psid * b / 2) / r - thd, wR = (xd - psid * b / 2) / r - thd;
    double tL = wheelTorque(pL, wL), tR = wheelTorque(pR, wR), tau = tL + tR;
    double c = cos(th), sn = sin(th);
    double a11 = Meq, a12 = Mb * L * c, a21 = Mb * L * c, a22 = IO;
    double b1 = tau / r + Mb * L * sn * thd * thd, b2 = Mb * g * L * sn - tau;
    double det = a11 * a22 - a12 * a21;
    o[0] = xd; o[1] = (b1 * a22 - a12 * b2) / det; o[2] = thd; o[3] = (a11 * b2 - a21 * b1) / det;
    o[4] = psid; o[5] = ((tL - tR) / r * (b / 2) - cyaw * psid) / Iz;      // izquierda más rápida = gira a la derecha
  }
  void step(double dt, double pL, double pR) {
    double k1[6], k2[6], k3[6], k4[6], t[6];
    deriv(s, pL, pR, k1);
    for (int i = 0; i < 6; i++) t[i] = s[i] + 0.5 * dt * k1[i];
    deriv(t, pL, pR, k2);
    for (int i = 0; i < 6; i++) t[i] = s[i] + 0.5 * dt * k2[i];
    deriv(t, pL, pR, k3);
    for (int i = 0; i < 6; i++) t[i] = s[i] + dt * k3[i];
    deriv(t, pL, pR, k4);
    for (int i = 0; i < 6; i++) s[i] += dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
  }
  // aceleración horizontal del punto donde está la IMU (h sobre el eje)
  double asensor(double pL, double pR, double h = 0.062) const {
    double o[6]; deriv(s, pL, pR, o); return o[1] + h * (o[3] * cos(s[2]) - s[3] * s[3] * sin(s[2]));
  }
};

int main(int argc, char** argv) {
  if (argc < 5 || strcmp(argv[1], "one")) { printf("uso: ./sim one KP KD KI [th0] [push] [giro]\n"); return 1; }
  Gains G;
  G.kp = atof(argv[2]); G.kd = atof(argv[3]); G.ki = atof(argv[4]);
  double th0 = argc > 5 ? atof(argv[5]) : 3.0, push = argc > 6 ? atof(argv[6]) : 0.0, turn = argc > 7 ? atof(argv[7]) : 0.0;
  double T = envd("T", 10.0);
  G.dzL = G.dzR = envd("DZ", 35.0);
  G.theta0 += envd("TH0E", 0.0);
  G.pwmMax = envd("PWMMAX", G.pwmMax); G.iMax = envd("IMAX", G.iMax);
  G.kpH = envd("KPH", G.kpH); G.kiH = envd("KIH", G.kiH); G.kdH = envd("KDH", G.kdH);

  std::mt19937 rng(1); std::normal_distribution<double> n01(0, 1);
  Plant p; p.KR *= envd("KRS", 1.0); p.dzPWM = envd("DZT", 46.0); p.b = envd("TRACK", p.b); p.Iz = envd("IZ", p.Iz);
  p.s[2] = th0 * M_PI / 180;
  Balancer bal; bal.g = G; bal.state = Balancer::MARCHA;

  const double Ts = 0.005; const int sub = 10;
  int pL = 0, pR = 0, pLd = 0, pRd = 0;
  FILE* f = fopen("one.csv", "w");
  fprintf(f, "t,theta,thetaMeas,uBal,uGiro,psi,psiRef,x,v\n");
  bool fell = false; double maxTh = 0, maxPwm = 0, maxEpsi = 0, tTurn = -1;
  for (double t = 0; t < T; t += Ts) {
    if (push != 0 && fabs(t - 3.0) < Ts / 2) p.s[3] += push * M_PI / 180 / 0.05;      // empujón
    double xdd = p.asensor(pLd, pRd);
    double acc = (p.s[2] + xdd / p.g * cos(p.s[2])) * 180 / M_PI + 0.5 * n01(rng);
    double gyro = p.s[3] * 180 / M_PI + 0.3 * n01(rng);
    double yawRate = p.s[5] * 180 / M_PI + 0.3 * n01(rng);
    // orden de giro: 'turn' grados en 1 s a partir de t = 6 s
    double yawRefRate = (turn != 0 && t >= 6.0 && t < 7.0) ? turn : 0.0;
    bal.step((float)acc, (float)gyro, (float)yawRate, (float)Ts, 0.0f, (float)yawRefRate, pL, pR);
    pLd = pL; pRd = pR;
    for (int i = 0; i < sub; i++) p.step(Ts / sub, pLd, pRd);
    double thd = p.s[2] * 180 / M_PI, psi = p.s[4] * 180 / M_PI;
    if (fabs(thd) > maxTh) maxTh = fabs(thd);
    if (fabs(bal.uBal) > maxPwm) maxPwm = fabs(bal.uBal);
    if (t > 7.0 && fabs(bal.psiRef - bal.psi) > maxEpsi) maxEpsi = fabs(bal.psiRef - bal.psi);
    if (bal.state == Balancer::CAIDO || fabs(thd) > 30) { fell = true; break; }
    if (((int)(t / Ts)) % 2 == 0)
      fprintf(f, "%.3f,%.3f,%.3f,%.2f,%.2f,%.3f,%.3f,%.4f,%.3f\n", t, thd, bal.th, bal.uBal, bal.uGiro, psi, bal.psiRef, p.s[0], p.s[1]);
  }
  fclose(f);
  printf("fell=%d maxTh=%.2f maxPwm=%.0f psiFinal=%.2f psiRefFinal=%.2f x=%.3f v=%.3f\n",
         fell, maxTh, maxPwm, p.s[4] * 180 / M_PI, bal.psiRef, p.s[0], p.s[1]);
  (void)tTurn; (void)maxEpsi;
  return 0;
}
