//## Librerias ##

//== MPU6050 ==
#include <MPU6050.h>

//== I2C ==
#include <Wire.h>

//== IOT control ==
#include "thingProperties.h"
//##############

//## Pines ##
// == Motor1 ==
int M1[3]={19, 18, 26};

// == Motor2 ==
int M2[3]={17, 16, 23};

//== Sensor IF ==
int SIF[6]={36, 39, 34, 35, 32, 33};
//#################

//## Variables ##
//Pesos del sensor IF
int peso[6]={-5,-3,-1,1,3,5};

//PID velocidad
static double kpvel=10;
static double kivel=1;
static double kdvel=0;

//PID angulo
static double kpang=10;
static double kiang=1;
static double kdang=0;

//PID linea
static double kplinea=1;
static double kilinea=0;
static double kdlinea=0;


//Establecer el objeto MPU
MPU6050 mpu(0x68);

void setup() {
  // Initialize serial and wait for port to open:
  Serial.begin(115200);

  Wire.begin(21,22);

  /*----- INICIAR MPU -----*/
  mpu.initialize();       //Inicia el mpu (pero el DMP aún no).

  /*----- CALIBRACIÓN MPU -----*/
  mpu.setDLPFMode(3);  //Filtro pasabajos: Corte = 42hz
  //mpu.setFullScaleGyroRange(1); //Resolución giroscopio: 500°/s
  //mpu.setFullScaleAccelRange(2); //Resolución acelerómetro: 8g

  // Carga de tus offsets
  mpu.setXGyroOffset(-10);
  mpu.setYGyroOffset(-60);
  mpu.setZGyroOffset(-36);

  mpu.setXAccelOffset(-4444);
  mpu.setYAccelOffset(-4461);
  mpu.setZAccelOffset(1042);

  //==Motores==
  
pinMode(M1[0],OUTPUT);
pinMode(M1[2],OUTPUT);
pinMode(M1[1],OUTPUT);
pinMode(M2[0],OUTPUT);
pinMode(M2[2],OUTPUT);
pinMode(M2[1],OUTPUT);

  //-----  CÓDIGO DE ESTABILIZACIÓN  -----
  delay(2000);

  //Descartar las primeras lecturas basura
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  for(int i = 0; i < 20; i++){
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    delay(5);
  }
  
  // Defined in thingProperties.h
  initProperties();
  Avance=0;
  Giro=0;
  Autonomo=false;

  // Connect to Arduino IoT Cloud
  ArduinoCloud.begin(ArduinoIoTPreferredConnection);
  
  /*
     The following function allows you to obtain more information
     related to the state of network and IoT Cloud connection and errors
     the higher number the more granular information you’ll get.
     The default is 0 (only errors).
     Maximum is 4
 */
  setDebugMessageLevel(2);
  ArduinoCloud.printDebugInfo();
}

void loop() {
  ArduinoCloud.update();
  // Your code here 
  static unsigned long tiempoAnterior=0;
  int intervalo=5000; //Medido en microsegundos
  if(micros()-tiempoAnterior>=intervalo){
    tiempoAnterior=micros();
    float dt=0.005; //medido en milisegundos

    
    //====  PID de giro  ====
    static double eLin=0.0;
    static double uGiro=0.0;
    static double ILinea=0;
    static double eAntLin = 0;
    
    if(Autonomo){
      //PID para deguir la linea
      int cantLeidos=0, posicion=0;
      for(int i=0; i<6; i++){
        posicion += convertirAColor(SIF[i])* peso[i];
        cantLeidos += convertirAColor(SIF[i]);
      }
      if (cantLeidos != 0){
        //El error es un número que indica si la línea está hacía la derecha o izquierda
        eLin = (double)posicion/cantLeidos;
      }

      //Proporcional
      double PLinea= kplinea*eLin;

      //Integral
      ILinea += eLin*dt*kilinea;

      //derivada
      double DLinea= kdlinea*(eLin - eAntLin)/dt;
      eAntLin=eLin;

      //Giro para seguir la linea
      uGiro= PLinea + ILinea + DLinea;
      
    } else{
      //Control manual del giro
      eLin=Giro-uGiro;

      //Proporcional
      double PLinea= kplinea*eLin;

      //Integral
      ILinea += eLin*dt*kilinea;

      //derivada
      double DLinea= kdlinea*(eLin - eAntLin)/dt;
      eAntLin=eLin;

      //Giro para seguir la linea
      uGiro= PLinea + ILinea + DLinea;
    }

    //====  Sensado  ====
    // obtener los datos crudos
    int16_t ax, ay, az;
    int16_t gx, gy,gz;
    mpu.getMotion6(&ax, &ay, &az,&gx, &gy, &gz);

    //transformar de datos digitales a valores fisicos
    static float axAnt=0.0;
    float angx=gx/65.5;
    float angAcel= atan2(ax,sqrt((long)az*az + (long)ay*ay))*(180/3.14159265359);
    float velx=ax/(4096.0*9.81)*(dt*1000);
    
    //Filtrar los angulos para evitar desviaciones
    static float angFil=0.0;
    angFil=0.98*(angFil+angx*dt)+0.02*angAcel;

    //Registro de los valores actuales
    Angulo=angFil;
    Speed=velx;
    
    
    //====  PID de velocidad  ====
    static int vel=0;
    if(Autonomo){
      //Velocidad crucero
      vel=128;
    } else{
      vel=Avance;
    }

    //Error de velocidad
    float eVel=vel-velx;

    //Proporcion de velocidad
    float PVel= eVel*kpvel*dt;

    //Integrador de velocidad
    static double IVel =0;
    IVel += eVel*kivel;

    //Derivador de velocidad
    static double eAntVel=0;
    double DVel = kdvel*(eVel-eAntVel)/dt;
    eAntVel=eVel;
    
    //Salida de velocidad
    double outVel= PVel+IVel+DVel;
    outVel = constrain(outVel,-255,255);
    
    //Función de transferencia 
    //En angulos y momentos de inercia pequeños la relación entre el angulo y la velocidad es de 1[m/s]:1[º]
    //La velocidad de los motores es de maximo ## a 255 ==> angulo=outVel*##/255
    double angObj=outVel*6/255;

    //====  PID angular ====
    //Error
    double eAng=angObj-angFil;

    //Proporcion de angulo
    double PAng = eAng*kpang;

    //Integracion de angulo
    static double IAng;
    IAng += eAng*kiang*dt;

    //Derivacion de angulo
    static double eAntAng=0;
    double DAng= kdang*(eAng - eAntAng)/dt;
    eAntAng=DAng;

    //Salida de angulo
    double outAng = PAng + IAng + DAng;

    //Transformar de vuelta a valor digital
    double uBal = outAng*255/6;
    uBal = constrain(uBal,-255,255);

    //====  Caido  ====
    bool caido = false;
    if(abs(angFil) > 40.0){
      uBal=0;
      uGiro=0;
      ILinea=0;
      IVel=0;
      IAng=0;
      caido=true;
    }

    //====  Mezclador  ====
    int u1 = uBal + uGiro;
    int u2 = uBal - uGiro;

    u1=constrain(u1,-255,255);
    u2=constrain(u2,-255,255);

    //RAMPA
    static int U1=0;
    static int U2=0;
    int paso=25;

    if(abs(angFil)>40){
      U1=0;
      U2=0;
    } else{
      U1=u1;
      U2=u2;
    }
    //====  Motores  ====
    motor1(U1);
    motor2(U2);

    //Velocidad y angulo
    Serial.print("[Avance, Angulo]: \t");
    Serial.print(velx);
    Serial.print("\t");
    Serial.print(angAcel);
    Serial.print("\t");
    Serial.print("\t");

    //Registrar los valores
    Serial.print("[uGiro, outVel, uBal]:\t");
    Serial.print(uGiro);
    Serial.print("\t");
    Serial.print(outVel);
    Serial.print("\t");
    Serial.print(uBal);
    Serial.print("\t");
    Serial.print("\t");
    
    //Registrar los errores
    Serial.print("[eLin, eVel, eAng]:\t");
    Serial.print(eLin);
    Serial.print("\t");
    Serial.print(eVel);
    Serial.print("\t");
    Serial.print(eAng);
    Serial.println("\n");
  }
}


void onAutonomoChange()  {
  // Add your code here to act upon Autonomo change
  Avance=0;
  Giro=0;
}
void onAvanceChange()  {
  // Se llama cuando cambia Avance desde el Dashboard
}

void onGiroChange()  {
  // Se llama cuando cambia Giro desde el Dashboard
}

void motor1(double u){
  /*
  Enviar la velocidad u al motor
  si u=0 el motor se detiene
  si u>0 el motor avanza
  si u<0 el motor retrocede
  */
  if(u==0){
    digitalWrite(M1[0],LOW);
    digitalWrite(M1[1],LOW);
  } else if(u>0){
    digitalWrite(M1[0],HIGH);
    digitalWrite(M1[1],LOW);
  }else if(u<0){
    digitalWrite(M1[0],LOW);
    digitalWrite(M1[1],HIGH);
  }
  analogWrite(M1[2],abs(u));
}

void motor2(double u){
  /*
  Enviar la velocidad u al motor
  si u=0 el motor se detiene
  si u>0 el motor avanza
  si u<0 el motor retrocede
  */
  if(u==0){
    digitalWrite(M2[0],LOW);
    digitalWrite(M2[1],LOW);
  } else if(u>0){
    digitalWrite(M2[0],HIGH);
    digitalWrite(M2[1],LOW);
  }else if(u<0){
    digitalWrite(M2[0],LOW);
    digitalWrite(M2[1],HIGH);
  }
  analogWrite(M2[2],abs(u));
}

int convertirAColor(int pinAnalogico){
  if(analogRead(pinAnalogico) > 3500){
    return 1; //Color negro
  }
  else{
    return 0; //Color blanco
  }
}
