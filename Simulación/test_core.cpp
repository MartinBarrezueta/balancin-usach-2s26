#include <cstdio>
#include <cmath>
#include "../balancin_v3/control_core.h"
static int fails=0;
#define CHECK(c) do{ if(!(c)){ printf("FALLA: %s (línea %d)\n",#c,__LINE__); fails++; } }while(0)
int main(){
  const float dt=0.005f; int pl,pr;
  // 1) desarmado: sin salida aunque haya inclinación
  { Balancer b; for(int i=0;i<100;i++) b.step(5,0,0,dt,0,0,pl,pr); CHECK(b.state==Balancer::DESARMADO && pl==0 && pr==0); }
  // 2) armado: exige 0,5 s dentro de ±3°; fuera de banda reinicia el conteo
  { Balancer b; b.requestArm();
    for(int i=0;i<60;i++) b.step(1,0,0,dt,0,0,pl,pr);  CHECK(b.state==Balancer::ARMANDO);
    b.step(10,0,0,dt,0,0,pl,pr);                        // se sale de la banda (el filtro aún arrastra el ángulo)
    for(int i=0;i<150;i++) b.step(0,0,0,dt,0,0,pl,pr);  CHECK(b.state==Balancer::MARCHA); }
  // 3) signos: inclinado hacia adelante -> PWM positivo en ambas ruedas
  { Balancer b; b.state=Balancer::MARCHA; b.g.ki=0; for(int i=0;i<200;i++) b.step(4,0,0,dt,0,0,pl,pr);
    CHECK(pl>0 && pr>0); }
  // 4) inclinado hacia atrás -> negativo
  { Balancer b; b.state=Balancer::MARCHA; b.g.ki=0; for(int i=0;i<200;i++) b.step(-4,0,0,dt,0,0,pl,pr);
    CHECK(pl<0 && pr<0); }
  // 5) tope de PWM y corte por caída
  { Balancer b; b.state=Balancer::MARCHA; for(int i=0;i<400;i++) b.step(20,0,0,dt,0,0,pl,pr);
    CHECK(abs(pl)<=(int)b.g.pwmMax && abs(pr)<=(int)b.g.pwmMax);
    for(int i=0;i<400;i++) b.step(30,0,0,dt,0,0,pl,pr);
    CHECK(b.state==Balancer::CAIDO && pl==0 && pr==0); }
  // 6) giro: la diferencia entre ruedas respeta el tope y el equilibrio tiene prioridad
  { Balancer b; b.state=Balancer::MARCHA; b.g.ki=0;
    for(int i=0;i<200;i++) b.step(0,0,0,dt,0,1000,pl,pr);
    CHECK(pl>pr); CHECK(fabsf(b.uGiro)<=b.g.giroMax+1e-3f); }
  // 7) zona muerta: salida cero para u=0, y arranca en dz para u pequeño
  { Balancer b; CHECK(b.comp(0,35)==0); CHECK(b.comp(10,35)>=45); CHECK(b.comp(-10,35)<=-45); }
  // 8) integral acotada
  { Balancer b; b.state=Balancer::MARCHA; b.g.ki=500; for(int i=0;i<2000;i++) b.step(2,0,0,dt,0,0,pl,pr);
    CHECK(fabsf(b.integ)<=b.g.iMax+1e-3f); }
  // 9) sensor de línea: calibra y encuentra la posición
  { LineSensor L; L.resetCal(); int w[6]={300,300,300,300,300,300}, k[6]={3900,3900,3900,3900,3900,3900};
    L.feedCal(w); L.feedCal(k);
    int r[6]={300,300,3900,3900,300,300}; L.read(r,0.01f); CHECK(L.found && fabsf(L.err)<0.01f);   // centrada
    int d[6]={300,300,300,300,3900,3900}; L.read(d,0.01f); CHECK(L.found && L.err>1.5f);            // línea a la derecha (+)
    int n[6]={300,300,300,300,300,300}; float e0=L.err; L.read(n,0.01f); CHECK(!L.found && L.err==e0); } // línea perdida: conserva el error
  // 10) rumbo: la guiñada se integra con signo (+ = derecha) y el error de rumbo genera salida diferencial hacia ese lado
  { Balancer b; b.state=Balancer::MARCHA; b.g.ki=0;
    for(int i=0;i<200;i++) b.step(0,0,20,dt,0,0,pl,pr);          // gira a 20 °/s a la derecha durante 1 s
    CHECK(fabsf(b.psi-20.0f)<0.5f);
    CHECK(b.uGiro<0 && pl<pr);                                    // pasó de largo la referencia (0): corrige hacia la izquierda
    Balancer c; c.state=Balancer::MARCHA; c.g.ki=0;
    for(int i=0;i<100;i++) c.step(0,0,0,dt,0,10,pl,pr);          // pide girar a 10 °/s a la derecha
    CHECK(c.uGiro>0 && pl>pr); }
  // 11) rumbo: la referencia no se aleja más de yawLead y el equilibrio conserva la prioridad
  { Balancer b; b.state=Balancer::MARCHA; b.g.ki=0;
    for(int i=0;i<2000;i++) b.step(0,0,0,dt,0,500,pl,pr);
    CHECK(fabsf(b.psiRef-b.psi)<=b.g.yawLead+1e-3f);
    Balancer c; c.state=Balancer::MARCHA; c.g.ki=0; c.g.pwmMax=100;
    for(int i=0;i<300;i++) c.step(0,0,0,dt,0,500,pl,pr);         // sin carga de equilibrio: el giro puede usar hasta giroMax
    CHECK(fabsf(c.uGiro)<=c.g.giroMax+1e-3f);
    Balancer d; d.state=Balancer::MARCHA; d.g.ki=0; d.g.pwmMax=100; d.g.kp=16;
    for(int i=0;i<400;i++) d.step(6,0,0,dt,0,500,pl,pr);         // equilibrio exigente: el giro se reduce
    CHECK(fabsf(d.uBal)+fabsf(d.uGiro)<=d.g.pwmMax+1e-3f); }
  printf(fails? "%d pruebas fallaron\n":"Todas las pruebas del núcleo pasan\n", fails);
  return fails;
}
