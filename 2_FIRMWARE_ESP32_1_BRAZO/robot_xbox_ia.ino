/*
  robot_xbox_ia.ino  —  ESP32 #1 (NodeMCU): Xbox + Servos
  =========================================================
  Recibe la zona detectada del ESP32 #2 (FOMO) por UART2
  y ejecuta el pick automático.

  CONEXIÓN FÍSICA con ESP32 #2:
    GPIO26 (RX2) ← GPIO25 (TX) del ESP32 #2
    GND          ← GND del ESP32 #2

  MODOS:
    DPad IZQ → MODO MANUAL (mando controla servos)
    DPad DER → MODO IA     (espera zona del ESP32 #2)
    DPad ARR → HOME
    DPad ABA → TRANSPORTE

  MODO MANUAL:
    X=BASE  Y=BRAZO1  A=BRAZO2  B=PINZA
    Joystick izquierdo mueve el servo seleccionado
    LB=lento  RB=rápido
*/

#include <Bluepad32.h>
#include <ESP32Servo.h>

// ══════════════════════════════════════════════════════════════
//  UART2 — recibe zona del ESP32 #2 (FOMO)
// ══════════════════════════════════════════════════════════════
#define UART2_RX 26   // GPIO26 ← TX del ESP32 #2
#define UART2_TX 25   // no usado (ESP32 #1 no envía a #2)

char uart2Buf[32];
int  uart2Pos = 0;

// ══════════════════════════════════════════════════════════════
//  SERVOS
// ══════════════════════════════════════════════════════════════
Servo servoBase, servoBrazo1, servoBrazo2, servoPinza;

const int PIN_BASE   = 13;
const int PIN_BRAZO1 = 14;
const int PIN_BRAZO2 = 16;
const int PIN_PINZA  = 18;

const int BASE_MIN=15, BASE_MAX=170, BASE_HOME=118;
const int B1_MIN=1,    B1_MAX=70;
const int B2_MIN=0,    B2_MAX=160;
const int PINZA_MIN=30,PINZA_MAX=150;
const int PINZA_OPEN=30, PINZA_GRAB=150;
const int TRANSPORT_A1=30, TRANSPORT_A2=100;

int basePos=BASE_HOME, brazo1Pos=40, brazo2Pos=40, pinzaPos=PINZA_OPEN;
bool baseAttached = false;
const bool DETACH_BASE = true;

// ══════════════════════════════════════════════════════════════
//  ZONAS
// ══════════════════════════════════════════════════════════════
// a1, a2 = posición de APROXIMACIÓN. grip = cierre parcial calibrado.
// El pick se detiene en posición — el usuario continúa en MANUAL si necesita.
struct Zone { const char* name; int base, a1, a2, grip; };
// CALIBRADO: A1=10, A2=160, G=60 igual para todas. Solo B varía por zona.
// Z_LEFT_LOW eliminada — el servomotor no alcanza esa posición.
const Zone ZONES[] = {
    {"Z_LEFT_UP",   150, 10, 160, 60},   // B=150
    {"Z_FRONT",     109, 10, 160, 60},   // B=109
    {"Z_RIGHT_UP",   53, 10, 160, 60},   // B=53 calibrado
    {"Z_RIGHT_LOW",  15, 10, 160, 60},   // B=15
};
const int NUM_ZONES = 4;

// ══════════════════════════════════════════════════════════════
//  MODO ROBOT
// ══════════════════════════════════════════════════════════════
enum RobotMode { ROBOT_MANUAL, ROBOT_AI };
RobotMode robotMode = ROBOT_MANUAL;

// ══════════════════════════════════════════════════════════════
//  BLUEPAD32
// ══════════════════════════════════════════════════════════════
ControllerPtr myControllers[BP32_MAX_GAMEPADS];
const uint16_t BTN_A=1,BTN_B=2,BTN_X=4,BTN_Y=8,BTN_LB=16,BTN_RB=32;
const int DEADZONE=140, BASE_DZ=190;
enum ServoMode { MODE_BASE, MODE_BRAZO1, MODE_BRAZO2, MODE_PINZA };
ServoMode currentMode = MODE_BASE;
uint16_t prevButtons=0; uint8_t prevDpad=0;
unsigned long lastMove=0, lastPrint=0;

// ══════════════════════════════════════════════════════════════
//  FUNCIONES SERVO
// ══════════════════════════════════════════════════════════════
void attachBase() {
    if (!baseAttached) {
        servoBase.setPeriodHertz(50); servoBase.attach(PIN_BASE,500,2400);
        delay(120); servoBase.write(basePos); delay(150);
        baseAttached=true;
    }
}
void detachBase() {
    if (DETACH_BASE && baseAttached) { delay(250); servoBase.detach(); baseAttached=false; }
}
void writeServo(Servo &s, int &cur, int nw, int mn, int mx) {
    nw=constrain(nw,mn,mx); if(nw==cur)return; cur=nw; s.write(cur);
}
void moveServo(Servo &s, int &cur, int tgt, int mn, int mx, int ms) {
    tgt=constrain(tgt,mn,mx);
    int step=(tgt>cur)?1:-1;
    while(cur!=tgt){ cur+=step; s.write(cur); delay(ms); BP32.update(); }
    delay(40);
}
void attachSafe(Servo &s, int pin, int pos, int ms) {
    s.setPeriodHertz(50); s.attach(pin,500,2400); delay(100); s.write(pos); delay(ms);
}
void safeStartup() {
    delay(2500);
    attachSafe(servoPinza, PIN_PINZA,  pinzaPos,  250);
    attachSafe(servoBrazo2,PIN_BRAZO2, brazo2Pos, 300);
    attachSafe(servoBrazo1,PIN_BRAZO1, brazo1Pos, 350);
    attachBase(); delay(800); detachBase();
    Serial.println("Servos listos.");
}
void goHome() {
    moveServo(servoPinza, pinzaPos, PINZA_OPEN,   PINZA_MIN,PINZA_MAX,4);
    moveServo(servoBrazo2,brazo2Pos,40,           B2_MIN,B2_MAX,8);
    moveServo(servoBrazo1,brazo1Pos,40,           B1_MIN,B1_MAX,12);
    delay(300); attachBase();
    moveServo(servoBase,  basePos,  BASE_HOME,    BASE_MIN,BASE_MAX,18);
    detachBase(); Serial.println("HOME listo.");
}
void goTransport() {
    moveServo(servoBrazo2,brazo2Pos,TRANSPORT_A2,B2_MIN,B2_MAX,8);
    moveServo(servoBrazo1,brazo1Pos,TRANSPORT_A1,B1_MIN,B1_MAX,12);
    Serial.println("TRANSPORTE listo.");
}

// ══════════════════════════════════════════════════════════════
//  SECUENCIA DE PICK
// ══════════════════════════════════════════════════════════════
void executePick(int zi) {
    const Zone& z = ZONES[zi];
    Serial.print("Pick: "); Serial.print(z.name);
    Serial.print("  base="); Serial.print(z.base);
    Serial.print("  A1="); Serial.print(z.a1);
    Serial.print("  A2="); Serial.print(z.a2);
    Serial.print("  G="); Serial.println(z.grip);

    // 1. Abrir pinza y subir a posición de transporte (seguro para rotar)
    moveServo(servoPinza, pinzaPos, PINZA_OPEN,   PINZA_MIN,PINZA_MAX,4);
    moveServo(servoBrazo2,brazo2Pos,TRANSPORT_A2, B2_MIN,B2_MAX,8);
    moveServo(servoBrazo1,brazo1Pos,TRANSPORT_A1, B1_MIN,B1_MAX,12);
    delay(200);

    // 2. Rotar base hacia la zona
    attachBase();
    moveServo(servoBase, basePos, z.base, BASE_MIN,BASE_MAX,18);
    delay(200);

    // 3. Bajar a la posición de aproximación
    moveServo(servoBrazo1,brazo1Pos,z.a1, B1_MIN,B1_MAX,12);
    moveServo(servoBrazo2,brazo2Pos,z.a2, B2_MIN,B2_MAX,8);
    delay(300);

    // 4. Cerrar pinza parcialmente (grip calibrado)
    moveServo(servoPinza, pinzaPos, z.grip, PINZA_MIN,PINZA_MAX,4);
    delay(300);

    // 5. SE DETIENE AQUÍ — brazo queda sobre el objeto
    // El usuario puede cambiar a MANUAL (DPad ←) y continuar desde esta posición
    Serial.println("PICK_DONE");
    Serial.println("EN POSICION — usa DPad IZQ para ajuste manual si es necesario");
}

// ══════════════════════════════════════════════════════════════
//  UART2 — recibir zona del ESP32 #2
// ══════════════════════════════════════════════════════════════
void processUSBSerial() {
    static char usbBuf[32]; static int usbPos=0;
    while (Serial.available()) {
        int c = Serial.read();
        if (c=='\n'||c=='\r') {
            if (usbPos>0) {
                usbBuf[usbPos]='\0';

                if (strcmp(usbBuf,"MODO IA")==0)     { robotMode=ROBOT_AI;     Serial.println("MODO IA"); }
                if (strcmp(usbBuf,"MODO MANUAL")==0) { robotMode=ROBOT_MANUAL; Serial.println("MODO MANUAL"); }
                if (strcmp(usbBuf,"HOME")==0)        { goHome(); }
                if (strcmp(usbBuf,"TRANSPORT")==0)   { goTransport(); }

                // Laptop manda TARGET <zona> — ejecuta pick directo sin FOMO ESP32
                if (strncmp(usbBuf,"TARGET ",7)==0) {
                    char* zName = usbBuf+7;
                    int zi=-1;
                    for(int z=0;z<NUM_ZONES;z++)
                        if(strcmp(zName,ZONES[z].name)==0){zi=z;break;}
                    if(zi>=0) {
                        robotMode=ROBOT_AI;
                        executePick(zi);
                    } else {
                        Serial.println("NOTFOUND");
                    }
                }

                usbPos=0;
            }
        } else if (usbPos<31) { usbBuf[usbPos++]=(char)c; }
    }
}

void processUART2() {
    while (Serial2.available()) {
        int c = Serial2.read();
        if (c=='\n'||c=='\r') {
            if (uart2Pos>0) {
                uart2Buf[uart2Pos]='\0';
                Serial.print("[ESP32#2] "); Serial.println(uart2Buf);
                if (strncmp(uart2Buf,"TARGET ",7)==0) {
                    char* zName = uart2Buf+7;
                    int zi=-1;
                    for(int z=0;z<NUM_ZONES;z++)
                        if(strcmp(zName,ZONES[z].name)==0){zi=z;break;}
                    if(zi>=0) executePick(zi);
                    else Serial.println("NOTFOUND");
                }
                uart2Pos=0;
            }
        } else if (uart2Pos<31) {
            uart2Buf[uart2Pos++]=(char)c;
        }
    }
}

// ══════════════════════════════════════════════════════════════
//  CONTROL MANUAL (Bluepad32)
// ══════════════════════════════════════════════════════════════
int axisDelta(int v, int step, int dz) {
    if(abs(v)<dz)return 0;
    int m=constrain(map(abs(v),dz,512,1,step),1,step);
    return v>0?m:-m;
}

void processGamepad(ControllerPtr ctl) {
    uint16_t btn=ctl->buttons(), pressed=btn&~prevButtons;
    uint8_t  dp=ctl->dpad(),    dpPressed=dp&~prevDpad;

    if(dpPressed&DPAD_LEFT)  { robotMode=ROBOT_MANUAL; Serial.println("MODO MANUAL"); }
    if(dpPressed&DPAD_RIGHT) { robotMode=ROBOT_AI;     Serial.println("MODO IA — esperando zona del ESP32 #2"); }
    if(dpPressed&DPAD_UP)    goHome();
    if(dpPressed&DPAD_DOWN)  goTransport();

    if(robotMode==ROBOT_AI){ prevButtons=btn; prevDpad=dp; return; }

    if(pressed&BTN_X){currentMode=MODE_BASE;   attachBase(); Serial.println("BASE");}
    if(pressed&BTN_Y){currentMode=MODE_BRAZO1; Serial.println("BRAZO1");}
    if(pressed&BTN_A){currentMode=MODE_BRAZO2; Serial.println("BRAZO2");}
    if(pressed&BTN_B){currentMode=MODE_PINZA;  Serial.println("PINZA");}

    int step=2; unsigned long iv=35;
    if(btn&BTN_LB){step=1;iv=75;} if(btn&BTN_RB){step=3;iv=24;}
    if(currentMode==MODE_BASE)  {step=1;iv=35;if(btn&BTN_LB)iv=75;if(btn&BTN_RB){step=2;iv=25;}}
    if(currentMode==MODE_BRAZO1){bool dn=ctl->axisY()>DEADZONE;step=dn?1:2;iv=dn?80:32;}
    if(currentMode==MODE_BRAZO2){bool dn=ctl->axisY()>DEADZONE;step=dn?1:2;iv=dn?85:34;}
    if(currentMode==MODE_PINZA) {step=5;iv=18;if(btn&BTN_LB){step=2;iv=40;}if(btn&BTN_RB){step=8;iv=12;}}

    unsigned long now=millis();
    if(now-lastMove>=iv){
        lastMove=now;
        int lx=ctl->axisX(),ly=ctl->axisY(),d=0;
        if(currentMode==MODE_BASE)  {d=axisDelta(lx,step,BASE_DZ);if(d){attachBase();writeServo(servoBase,basePos,basePos+d,BASE_MIN,BASE_MAX);}}
        if(currentMode==MODE_BRAZO1){d=axisDelta(-ly,step,DEADZONE);if(d)writeServo(servoBrazo1,brazo1Pos,brazo1Pos+d,B1_MIN,B1_MAX);}
        if(currentMode==MODE_BRAZO2){d=axisDelta(ly,step,DEADZONE); if(d)writeServo(servoBrazo2,brazo2Pos,brazo2Pos+d,B2_MIN,B2_MAX);}
        if(currentMode==MODE_PINZA) {d=axisDelta(-ly,step,DEADZONE);if(d)writeServo(servoPinza,pinzaPos,pinzaPos+d,PINZA_MIN,PINZA_MAX);}
    }
    if(millis()-lastPrint>=1200){
        lastPrint=millis();
        Serial.print(robotMode==ROBOT_AI?"[IA]":"[MANUAL]");
        Serial.print(" B=");Serial.print(basePos);
        Serial.print(" A1=");Serial.print(brazo1Pos);
        Serial.print(" A2=");Serial.print(brazo2Pos);
        Serial.print(" G=");Serial.println(pinzaPos);
    }
    prevButtons=btn; prevDpad=dp;
}

// ══════════════════════════════════════════════════════════════
//  CALLBACKS BLUEPAD32
// ══════════════════════════════════════════════════════════════
void onConnected(ControllerPtr ctl) {
    for(int i=0;i<BP32_MAX_GAMEPADS;i++)
        if(!myControllers[i]){myControllers[i]=ctl;Serial.println("MANDO CONECTADO");return;}
}
void onDisconnected(ControllerPtr ctl) {
    for(int i=0;i<BP32_MAX_GAMEPADS;i++)
        if(myControllers[i]==ctl){myControllers[i]=nullptr;Serial.println("MANDO DESCONECTADO");return;}
}
void processControllers() {
    for(int i=0;i<BP32_MAX_GAMEPADS;i++){
        auto c=myControllers[i];
        if(c&&c->isConnected()&&c->isGamepad()) processGamepad(c);
    }
}

// ══════════════════════════════════════════════════════════════
//  SETUP / LOOP
// ══════════════════════════════════════════════════════════════
void setup() {
    Serial.begin(115200);
    Serial2.begin(115200, SERIAL_8N1, UART2_RX, UART2_TX);
    delay(1000);
    Serial.println("=== BRAZO ROBOTICO v3 (dual ESP32) ===");
    Serial.println("DPad IZQ=MANUAL  DPad DER=IA  DPad ARR=HOME  DPad ABA=TRANSPORTE");
    Serial.println("UART2 escuchando zona del ESP32 #2 en GPIO26");

    ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2); ESP32PWM::allocateTimer(3);
    safeStartup();

    BP32.setup(&onConnected, &onDisconnected);
    BP32.enableNewBluetoothConnections(true);
    Serial.println("Sistema listo.");
}

void loop() {
    BP32.update();
    processControllers();
    processUART2();
    processUSBSerial();
    delay(5);
}
