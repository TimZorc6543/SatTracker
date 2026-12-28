// Build only on a host with mock Arduino APIs. NOT an Arduino hardware build.
#define SATTRACKER_HOST_TEST
#include "../../firmware/SatTracker/SatTracker.ino"
#include <cassert>
#include <iostream>
int cmd(const char* s){strcpy(line,s);return command();}
void step(int n,bool feed=true){
 for(int i=0;i<n;i++){
   if(i%24==0){fake_ms++;adcAt=fake_ms;if(feed)heartbeat=fake_ms;}
   tick(nullptr);
 }
}
void prepare(){
  timerOK=true;volts=12.1;adcAt=heartbeat=fake_ms;
  assert(cmd("RESET")==0);
  assert(cmd("ZERO -1000 1000 -1000 1000 6600 1500")==0);
}
int main(){
 prepare();assert(cmd("NEW")==0);
 assert(cmd("P 0 10 -10")==0);assert(cmd("P 1 25 -25")==0);
 assert(cmd("P 2 35 -35")==0);assert(cmd("P 3 35 -35")==0);assert(cmd("END")==0);
 char go[64];sprintf(go,"GO %lu -1 -1",(unsigned long)fake_ms+200);assert(cmd(go)==0);
 step(200*24+5*TICKS);assert(mode==0&&pos[0]==35&&pos[1]==-35&&!fault);
 assert(pins[STEP[0]]==0&&pins[STEP[1]]==0);
 std::cout<<"simultaneous exact endpoint passed\n";
 assert(cmd("NEW")==0);assert(cmd("P 0 1001 0")==9);assert(cmd("P 0 100 0")==10);
 assert(cmd("P 1 35 -35")==8);
 std::cout<<"limit, acceleration, sequence rejection passed\n";
 assert(cmd("NEW")==0);assert(cmd("P 0 50 -50")==0);
 assert(cmd("P 1 65 -65")==0);assert(cmd("P 2 65 -65")==0);
 sprintf(go,"GO %lu -1 -1",(unsigned long)fake_ms+200);assert(cmd(go)==0);
 step(200*24+TICKS/2);assert(cmd("STOP")==0);step(5*TICKS);
 assert(mode==0&&!fault&&homed);assert(pos[0]==50&&pos[1]==-50);
 std::cout<<"normal stop retains home passed\n";
 prepare();assert(cmd("NEW")==0);assert(cmd("P 0 5 5")==0);
 sprintf(go,"GO %lu -1 -1",(unsigned long)fake_ms+200);assert(cmd(go)==0);
 step(200*24+2*TICKS);assert(fault==BUFFER&&!homed);
 std::cout<<"buffer underrun faults passed\n";
 prepare();step(1900*24,false);assert(fault==LINK_LOST&&!homed);
 std::cout<<"watchdog invalidates home passed\n";
 prepare();assert(cmd("ESTOP")==0&&!homed&&fault==ESTOP&&mode==0);
 std::cout<<"emergency stop passed\n";
 uint8_t packet[11]={0x55,0x53,0x00,0x40,0x00,0xc0,0x00,0x20,0,0,0};
 for(int i=0;i<10;i++)packet[10]+=packet[i];
 Serial1.bytes.push_back(1);for(auto x:packet)Serial1.bytes.push_back(x);imuService();
 assert(anglesSeq==1&&angles[0]==16384&&angles[1]==-16384&&angles[2]==8192);
 packet[10]++;for(auto x:packet)Serial1.bytes.push_back(x);imuService();assert(anglesSeq==1);
 std::cout<<"IMU checksum and signed values passed\n";
 report(0);assert(client.out.find("ST1 ")==0);std::cout<<client.out;
}
