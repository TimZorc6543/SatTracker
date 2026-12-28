/* SatTracker v1 / Arduino UNO R4 WiFi / EXOS-1
   One 24 kHz timer interpolates both axes between 100 ms absolute positions.
   Laptop plans; R4 independently checks every frame. No orbit math here.
   Read README and commission with antenna removed before enabling motion. */
#include <Arduino.h>
#include <FspTimer.h>
#include <WiFiS3.h>
#include "Network.h"

#ifndef SATTRACKER_HOST_TEST
constexpr bool COMMISSIONED = false;
#else
constexpr bool COMMISSIONED = true; // host test only; never define for an Arduino build
#endif  // deliberate opt-in after bench checks
constexpr bool BEEP = true;
constexpr uint32_t IMU_BAUD = 9600;    // check actual WT901C-TTL revision
constexpr int EN[2]={10,13}, STEP[2]={9,12}, DIR[2]={8,11};
constexpr int HZ=24000, TICKS=2400, N=64;
constexpr long MAX_RATE=6600, MAX_ACCEL=1500;
constexpr uint32_t WATCHDOG_MS=1800;
constexpr float WARN_V=10.9f, CRITICAL_V=10.5f, MAX_V=13.05f;
constexpr float ADC_SCALE=5.0f*(1990.0f+970.0f)/970.0f*(12.26f/12.36f)/16383.0f;

// State: 0 idle, 1 scheduled, 2 moving, 3 braking. Fault values below.
enum Fault { OK, ESTOP, LINK_LOST, BATTERY, LIMIT, SPEED, BUFFER, TIMER, PROTOCOL };
volatile int fault=OK, mode=0;
volatile bool homed=false, ended=false, stopRequested=false, driveEnabled=false;
volatile long pos[2]={0,0}, lo[2]={0,0}, hi[2]={0,0};
volatile long frames[N][2];
volatile int head=0,tail=0,sub=0;
volatile long seq=0, consumed=0;
volatile long trackingStart=-1,trackingEnd=-1;
volatile uint32_t heartbeat=0, startAt=0, adcAt=0;
long target[2]={0,0}, previous[2]={0,0}; // accepted frame / speed
long stepDelta[2]={0,0}, accum[2]={0,0}, dir[2]={1,1};
long frameSpeed=660,frameAccel=17,brakeStep=15;
float volts=0;
FspTimer clockTimer;
WiFiServer server(5000);
WiFiClient client;
bool session=false,timerOK=false;
uint32_t clientSince=0;
char line[96]; int used=0; bool malformed=false;
volatile uint8_t cue=0;

// Hold an already energized, balanced mount on motion faults; release only on
// unsafe battery/timer. Independent physical power cut is still necessary.
void disableDrive(){digitalWrite(EN[0],HIGH);digitalWrite(EN[1],HIGH);driveEnabled=false;}
void enableDrive(){digitalWrite(EN[0],LOW);digitalWrite(EN[1],LOW);driveEnabled=true;}
void trip(int reason){
  mode=0;homed=false;ended=false;stopRequested=false;head=tail=0;
  if(!fault) fault=reason;
  if(reason==BATTERY || reason==TIMER) disableDrive();
  cue=reason==ESTOP?35:12;
}
void alarm(int reason){noInterrupts();trip(reason);interrupts();}
void clearQueue(){
  head=tail=sub=0;seq=consumed=0;ended=false;stopRequested=false;
  trackingStart=trackingEnd=-1;
  for(int i=0;i<2;i++){target[i]=pos[i];previous[i]=stepDelta[i]=accum[i]=0;}
}
void finish(){mode=0;stopRequested=false;ended=false;head=tail=0;cue=9;}

void tick(timer_callback_args_t*){
  static int check=0;
  if(++check==24){
    check=0; uint32_t now=millis();
    if(homed && now-heartbeat>WATCHDOG_MS){trip(LINK_LOST);return;}
    if(driveEnabled && (!adcAt || now-adcAt>500)){trip(BATTERY);return;}
  }
  if(fault || !mode)return;
  if(mode==1){
    if(stopRequested){finish();return;}
    if(int32_t(millis()-startAt)<0)return;
    mode=2;cue=7;
  }
  if(sub==0){
    if(stopRequested)mode=3;
    if(mode==3){
      // Brake from the last fully executed interval. Reduce each axis's
      // signed pulses/interval, keeping the direction and checking limits.
      for(int i=0;i<2;i++)stepDelta[i]=max(0L,stepDelta[i]-brakeStep);
      if(!stepDelta[0]&&!stepDelta[1]){finish();return;}
    }else{
      if(head==tail){if(ended)finish();else trip(BUFFER);return;}
      for(int i=0;i<2;i++){
        long d=frames[head][i]-pos[i];dir[i]=d<0?-1:1;stepDelta[i]=labs(d);
        digitalWrite(DIR[i],dir[i]>0?HIGH:LOW);
      }
      head=(head+1)%N;consumed++;
    }
    for(int i=0;i<2;i++){
      long end=pos[i]+dir[i]*stepDelta[i];
      if(end<lo[i]||end>hi[i]){trip(LIMIT);return;}
      accum[i]=0;
    }
  }
  bool fire[2]={false,false};
  for(int i=0;i<2;i++){
    accum[i]+=stepDelta[i];
    if(accum[i]>=TICKS){
      accum[i]-=TICKS;long next=pos[i]+dir[i];
      if(next<lo[i]||next>hi[i]){trip(LIMIT);return;}
      fire[i]=true;
    }
  }
  if(fire[0]||fire[1]){
    for(int i=0;i<2;i++)if(fire[i])digitalWrite(STEP[i],HIGH);
    delayMicroseconds(5);
    for(int i=0;i<2;i++)if(fire[i]){digitalWrite(STEP[i],LOW);pos[i]+=dir[i];}
  }
  sub=(sub+1)%TICKS;
}

// Battery uses SkyMount's measured divider and one-point correction.
void battery(){
  static uint32_t last=0,sum=0;static int n=0;
  uint32_t now=millis();if(now-last<10)return;last=now;
  sum+=analogRead(A0);
  if(++n==10){
    volts=(sum/10.0f)*ADC_SCALE;sum=0;n=0;adcAt=now;
    if(volts<CRITICAL_V||volts>MAX_V){if(!fault)alarm(BATTERY);else disableDrive();}
  }
}
bool batteryGood(){return adcAt && millis()-adcAt<350 && volts>=WARN_V && volts<=MAX_V;}

// WT901C-TTL: standard WIT 11-byte frames; 0x53 = signed angle counts,
// 0x54 = raw field. Report freshness and sequence numbers, not invented accuracy.
uint8_t imuPacket[11];int imuUsed=0;
int16_t angles[3]={0,0,0},mag[3]={0,0,0};
uint32_t anglesAt=0,magAt=0,anglesSeq=0,magSeq=0;
int16_t read16(const uint8_t* b){return int16_t(uint16_t(b[0])|(uint16_t(b[1])<<8));}
void imuService(){
  for(int budget=0;budget<160&&Serial1.available();budget++){
    int v=Serial1.read();if(v<0)break;
    if(!imuUsed&&v!=0x55)continue;
    imuPacket[imuUsed++]=uint8_t(v);
    if(imuUsed!=11)continue;
    uint8_t sum=0;for(int i=0;i<10;i++)sum+=imuPacket[i];
    if(sum==imuPacket[10]){
      if(imuPacket[1]==0x53){for(int i=0;i<3;i++)angles[i]=read16(imuPacket+2+2*i);anglesAt=millis();anglesSeq++;}
      if(imuPacket[1]==0x54){for(int i=0;i<3;i++)mag[i]=read16(imuPacket+2+2*i);magAt=millis();magSeq++;}
      imuUsed=0;
    }else{
      // Recover from a partial/noisy UART frame without losing the next header.
      int i=1;while(i<11&&imuPacket[i]!=0x55)i++;
      imuUsed=11-i;if(imuUsed)memmove(imuPacket,imuPacket+i,imuUsed);
    }
  }
}
void witWrite(uint8_t reg,uint16_t val){
  uint8_t cmd[]={0xFF,0xAA,reg,uint8_t(val),uint8_t(val>>8)};
  Serial1.write(cmd,sizeof cmd);
}
void witCal(uint16_t val){witWrite(0x69,0xB588);delay(25);witWrite(0x01,val);}
void witSave(){witWrite(0x69,0xB588);delay(25);witWrite(0,0);}

// Nonblocking, short original SkyMount notification patterns (not motor IO).
struct Beat{uint16_t hz,ms;};
const Beat startup[]={{1040,95},{0,28},{1560,95},{0,28},{2080,180},{0,0}};
const Beat connected[]={{2600,90},{1950,90},{1300,90},{650,200},{0,0}};
const Beat homeTune[]={{2000,55},{0,65},{2000,55},{0,130},{1000,120},{1500,170},{0,0}};
const Beat moving[]={{950,180},{0,90},{1900,45},{0,55},{1900,45},{0,0}};
const Beat doneTune[]={{1750,70},{0,90},{1750,70},{0,90},{1750,70},{0,180},{2850,290},{0,0}};
const Beat faultTune[]={{3100,50},{2200,60},{0,130},{3100,50},{2200,60},{0,220},{1200,230},{0,0}};
const Beat stopTune[]={{2900,75},{0,45},{2900,75},{0,45},{1450,120},{725,360},{0,0}};
const Beat lowTune[]={{1450,180},{0,110},{1100,200},{0,110},{750,350},{0,0}};
const Beat* music=nullptr; int note=0; uint32_t noteAt=0,noteDur=0;
void sound(uint8_t id){
  if(!BEEP)return;
  noTone(2);note=0;noteDur=0;
  music=id==2?startup:id==5?connected:id==4?homeTune:id==7?moving:id==9?doneTune:id==35?stopTune:id==27?lowTune:faultTune;
}
void soundService(){
  uint8_t ev;noInterrupts();ev=cue;cue=0;interrupts();if(ev)sound(ev);
  if(!music||millis()-noteAt<noteDur)return;
  Beat b=music[note++];if(!b.ms){music=nullptr;noTone(2);return;}
  if(b.hz)tone(2,b.hz);else noTone(2);noteAt=millis();noteDur=b.ms;
}

// Status is one ASCII line per command; error means command rejected.
void report(int err){
  char b[384];uint32_t now=millis();
  long r,d,q,s,done,l0,h0,l1,h1;int m,f,h;
  noInterrupts();r=pos[0];d=pos[1];q=(tail-head+N)%N;s=seq;done=consumed;m=mode;f=fault;h=homed;
  l0=lo[0];h0=hi[0];l1=lo[1];h1=hi[1];interrupts();
  snprintf(b,sizeof b,"ST1 %lu %ld %ld %ld %d %d %d %ld %ld %d %ld %ld %ld %ld %lu %lu %d %d %d %lu %lu %d %d %d %ld %d\n",
    (unsigned long)now,r,d,long(volts*1000),h,m,f,q,s,int(COMMISSIONED),l0,h0,l1,h1,
    (unsigned long)anglesSeq,(unsigned long)(anglesAt?now-anglesAt:999999),int(angles[0]),int(angles[1]),int(angles[2]),
    (unsigned long)magSeq,(unsigned long)(magAt?now-magAt:999999),int(mag[0]),int(mag[1]),int(mag[2]),done,err);
  client.print(b);
}
int command(){
  heartbeat=millis();long a,b,c,d,e,f;unsigned long when;char extra;
  if(!strcmp(line,"S"))return 0;
  if(!strcmp(line,"ESTOP")){alarm(ESTOP);return 0;}
  if(!strcmp(line,"STOP")){
    noInterrupts();if(mode)stopRequested=true;else clearQueue();interrupts();return 0;
  }
  if(!strcmp(line,"RESET")){
    if(mode||!timerOK||!batteryGood())return 1;
    noInterrupts();homed=false;fault=OK;clearQueue();disableDrive();interrupts();return 0;
  }
  if(!strncmp(line,"CAL ",4)){
    if(mode||homed)return 2;  // only at a stopped, unreferenced mount
    if(!strcmp(line,"CAL ACC"))witCal(1);
    else if(!strcmp(line,"CAL MAG"))witCal(7); // modern spherical fitting
    else if(!strcmp(line,"CAL MAGOLD"))witCal(2); // older WT901C firmware
    else if(!strcmp(line,"CAL FINISH"))witCal(0);
    else if(!strcmp(line,"CAL SAVE"))witSave();else return 3;
    return 0;
  }
  if(!COMMISSIONED||!timerOK||fault||!adcAt||millis()-adcAt>350||volts<CRITICAL_V||volts>MAX_V)return 4;
  if(sscanf(line,"ZERO %ld %ld %ld %ld %ld %ld %c",&a,&b,&c,&d,&e,&f,&extra)==6){
    if(!batteryGood()||mode||homed||a>=0||b<=0||c>=0||d<=0||a<-10000000||c<-10000000||b>10000000||d>10000000||e<100||e>MAX_RATE||f<100||f>MAX_ACCEL)return 5;
    noInterrupts();lo[0]=a;hi[0]=b;lo[1]=c;hi[1]=d;pos[0]=pos[1]=0;
    frameSpeed=e/10;frameAccel=f/100+2;brakeStep=max(1L,f/100);clearQueue();homed=true;enableDrive();interrupts();cue=4;return 0;
  }
  if(!homed)return 6;
  if(!strcmp(line,"NEW")){
    if(mode)return 7;
    noInterrupts();clearQueue();interrupts();return 0;
  }
  if(sscanf(line,"P %ld %ld %ld %c",&a,&b,&c,&extra)==3){
    if(ended||mode==3||a!=seq||(tail+1)%N==head)return 8;
    long next[2]={b,c};
    for(int i=0;i<2;i++){
      if(next[i]<lo[i]||next[i]>hi[i])return 9;
      long delta=next[i]-target[i];
      if(labs(delta)>frameSpeed||labs(delta-previous[i])>frameAccel)return 10;
    }
    noInterrupts();
    if(!homed||fault||mode==3||ended||(tail+1)%N==head){interrupts();return 8;}
    for(int i=0;i<2;i++){frames[tail][i]=next[i];previous[i]=next[i]-target[i];target[i]=next[i];}
    tail=(tail+1)%N;seq++;interrupts();return 0;
  }
  if(!strcmp(line,"END")){
    if(!seq||ended||labs(previous[0])>frameAccel||labs(previous[1])>frameAccel)return 11;
    noInterrupts();ended=true;interrupts();return 0;
  }
  if(sscanf(line,"GO %lu %ld %ld %c",&when,&a,&b,&extra)==3){
    int32_t wait=int32_t(uint32_t(when)-millis());
    if(!batteryGood()||mode||head==tail||sub||wait<150||wait>8000||!((a==-1&&b==-1)||(a>=0&&b>a)))return 12;
    noInterrupts();if(fault||!homed){interrupts();return 6;}
    startAt=uint32_t(when);trackingStart=a;trackingEnd=b;enableDrive();mode=1;interrupts();return 0;
  }
  return 3;
}
void signals(){
  static uint32_t lastLow=0;static int lit=-1;
  int next=fault?3:mode==2&&trackingStart>=0&&consumed>trackingStart&&consumed<=trackingEnd?(millis()/700%2?6:0):mode||!homed?4:5;
  if(!session&&!fault&&!mode)next=4;
  if(next!=lit){for(int p=3;p<=6;p++)digitalWrite(p,p==next?HIGH:LOW);lit=next;}
  if(adcAt&&volts<WARN_V&&!fault&&millis()-lastLow>20000){lastLow=millis();if(!music)sound(27);}
}
void setup(){
  for(int i=0;i<2;i++){pinMode(EN[i],OUTPUT);digitalWrite(EN[i],HIGH);pinMode(STEP[i],OUTPUT);digitalWrite(STEP[i],LOW);pinMode(DIR[i],OUTPUT);}
  for(int p=2;p<=6;p++){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
  for(int p=3;p<=6;p++){digitalWrite(p,HIGH);delay(140);}sound(2);
  while(music){soundService();delay(1);}for(int i=0;i<4;i++){for(int p=3;p<=6;p++)digitalWrite(p,i%2?HIGH:LOW);delay(100);}for(int p=3;p<=6;p++)digitalWrite(p,LOW);
  analogReadResolution(14);Serial.begin(115200);Serial1.begin(IMU_BAUD);
  uint8_t type=GPT_TIMER;int8_t c=FspTimer::get_available_timer(type);
  timerOK=c>=0&&clockTimer.begin(TIMER_MODE_PERIODIC,type,c,float(HZ),0.0f,tick)&&clockTimer.setup_overflow_irq()&&clockTimer.open()&&clockTimer.start();
  if(!timerOK)alarm(TIMER);
  WiFi.config(IPAddress(192,168,4,1));
  if(WiFi.beginAP(AP_SSID,AP_PASSWORD)!=WL_AP_LISTENING){alarm(PROTOCOL);while(true){soundService();signals();delay(20);}}
  delay(1000);server.begin();Serial.println(WiFi.localIP());
}
void loop(){
  battery();imuService();soundService();signals();
  if(!session){client=server.available();if(client){session=true;clientSince=millis();heartbeat=clientSince;used=0;malformed=false;cue=5;}}
  if(!session)return;
  if(!client.connected()||millis()-heartbeat>WATCHDOG_MS){
    if(homed||mode)alarm(LINK_LOST);
    client.stop();session=false;return;
  }
  for(int budget=0;budget<128&&client.available();budget++){
    int ch=client.read();if(ch<0)break;
    if(ch=='\n'){
      line[used]=0;int err=malformed?3:command();
      if(err&&mode)alarm(err==9?LIMIT:err==10?SPEED:PROTOCOL);
      report(err);used=0;malformed=false;break;
    }
    if(ch!='\r'){if(ch<32||ch>126||used>=int(sizeof(line)-1))malformed=true;else line[used++]=char(ch);}
  }
}
