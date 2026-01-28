#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

/*
 * ESP32 IMU processor - simplified version
 * - Wi-Fi station
 * - UDP IMU in/out @5005 (13B IMU + 4B altitude =17B)
 * - TCP Z-setpoint in @5000 (4B BE float)
 * - Processes IMU data and sends back with custom Z
 */

// credentials & ports
static const char* SSID        = "YOY 3140";
static const char* PASSWORD    = "1Xv501{0";
static const char* GROUND_IP   = "192.168.137.1";
static const uint16_t IMU_PORT = 5005;
static const uint16_t TCP_Z_PORT = 5000;

static WiFiUDP  udp;
static WiFiServer tcpZ(TCP_Z_PORT);

// Z setpoint
static volatile float targetZ_cm = 100.0f;

// simple low-pass
class LowPass {
  float alpha, prev;
  bool init;
public:
  LowPass(float a=0.3f): alpha(a), prev(0), init(true) {}
  float filter(float v) {
    if (init) { init=false; prev=v; return v; }
    return prev = alpha*v + (1-alpha)*prev;
  }
};

// 1-D Kalman for angle fusion
class Kalman1D {
  float qA,qB,rM;
  float angle,bias;
  float P[2][2];
public:
  Kalman1D(float qa=0.001f,float qb=0.003f,float rm=0.03f)
    : qA(qa), qB(qb), rM(rm), angle(0), bias(0) {
    memset(P,0,sizeof(P));
  }
  float update(float rate, float meas, float dt) {
    float ru = rate - bias;
    angle += dt * ru;
    P[0][0] += dt*(dt*P[1][1] - P[0][1] - P[1][0] + qA);
    P[0][1] -= dt*P[1][1];
    P[1][0] -= dt*P[1][1];
    P[1][1] += qB * dt;
    float S = P[0][0] + rM;
    float K0 = P[0][0]/S, K1 = P[1][0]/S;
    float y = meas - angle;
    angle += K0*y;
    bias  += K1*y;
    float p00=P[0][0], p01=P[0][1];
    P[0][0] = p00 - K0*p00;
    P[0][1] = p01 - K0*p01;
    P[1][0] = P[1][0] - K1*p00;
    P[1][1] = P[1][1] - K1*p01;
    return angle;
  }
};

// filters & estimators
static LowPass  lpf_ax, lpf_ay, lpf_az, lpf_mx, lpf_my;
static Kalman1D kfRoll, kfPitch, kfYaw;

// IMU buffers
static float ax,ay,az, gx,gy,gz, mx,my,mz;
static bool gotAcc=false, gotGyro=false, gotMag=false;

// altitude (custom Z input)
static float z_cm = 0;

// BE float helpers
inline float beFloat(const uint8_t*b){
  uint32_t u=(uint32_t(b[0])<<24)|(uint32_t(b[1])<<16)
           |(uint32_t(b[2])<<8)|b[3];
  float f; memcpy(&f,&u,4);
  return f;
}
inline void putBEFloat(uint8_t*dst,float v){
  uint32_t u; memcpy(&u,&v,4);
  dst[0]=u>>24; dst[1]=u>>16; dst[2]=u>>8; dst[3]=u;
}

// deg wrap
inline float wrapDeg(float r){
  float d=r*180.0f/M_PI;
  return fmodf(d+360.0f,360.0f);
}

void setup(){
  Serial.begin(115200);
  Serial.println("ESP32 IMU Processor Starting...");
  
  // Wi-Fi + UDP + TCP
  WiFi.mode(WIFI_STA);
  WiFi.begin(SSID,PASSWORD);
  Serial.print("Connecting to WiFi");
  while(WiFi.status()!=WL_CONNECTED) {
    delay(200);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected! IP: ");
  Serial.println(WiFi.localIP());
  
  udp.begin(IMU_PORT);
  tcpZ.begin();
  Serial.println("UDP and TCP servers started");
}

void loop(){
  // 1) TCP Z setpoint
  WiFiClient cl = tcpZ.available();
  if(cl){
    if(cl.connected() && cl.available()>=4){
      uint8_t b[4];
      cl.read(b,4);
      uint32_t u=(uint32_t(b[0])<<24)|(uint32_t(b[1])<<16)
               |(uint32_t(b[2])<<8)|b[3];
      float f; memcpy(&f,&u,4);
      targetZ_cm = f;
      Serial.print("Received Z setpoint: ");
      Serial.println(targetZ_cm);
    }
    cl.stop();
  }

  // 2) UDP IMU in + forward 17B
  int sz;
  while((sz=udp.parsePacket())>=13){
    uint8_t pkt[13];
    udp.read(pkt,13);

    // Set your custom Z value here
    z_cm = targetZ_cm; // Using the received Z setpoint as our custom Z

    // append z_cm
    uint8_t out[17];
    memcpy(out,pkt,13);
    putBEFloat(out+13,z_cm);

    udp.beginPacket(GROUND_IP,IMU_PORT);
    udp.write(out,17);
    udp.endPacket();

    // update IMU buffers
    uint8_t t=pkt[0];
    float x=beFloat(pkt+1), y=beFloat(pkt+5), z=beFloat(pkt+9);
    if(t==1){ ax=x; ay=y; az=z; gotAcc=true; }
    if(t==2){ gx=x; gy=y; gz=z; gotGyro=true; }
    if(t==3){ mx=x; my=y; mz=z; gotMag=true; }

    // Print IMU data
    Serial.print("IMU Type: ");
    Serial.print(t);
    Serial.print(" X: ");
    Serial.print(x);
    Serial.print(" Y: ");
    Serial.print(y);
    Serial.print(" Z: ");
    Serial.print(z);
    Serial.print(" Custom Z sent: ");
    Serial.println(z_cm);
  }

  // 3) IMU processing @250Hz
  static uint32_t last=micros();
  uint32_t now=micros();
  float dt=(now-last)*1e-6f;
  if(dt<0.004f) return;
  last=now;

  if(gotAcc && gotGyro){
    float axf=lpf_ax.filter(ax),
          ayf=lpf_ay.filter(ay),
          azf=lpf_az.filter(az);
    float rA=atan2f(ayf,azf),
          pA=atan2f(-axf,sqrtf(ayf*ayf+azf*azf));
    kfRoll.update(gx,rA,dt);
    kfPitch.update(gy,pA,dt);
    if(gotMag){
      float mxf=lpf_mx.filter(mx),
            myf=lpf_my.filter(my);
      kfYaw.update(gz,atan2f(myf,mxf),dt);
      gotMag=false;
    } else {
      kfYaw.update(gz,0,dt);
    }
    gotAcc=gotGyro=false;
  }
}