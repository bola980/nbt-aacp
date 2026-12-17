#include "volume_gate.hpp"
#include <cstdio>
static int n=0,f=0;
#define T(c) do{++n;if(!(c)){++f;printf("FAIL %d\n",__LINE__);}}while(0)
using namespace volgate;
static In base(){In i{};i.now=100000;i.volKeyAt=i.muteKeyAt=i.knobHeldAt=i.wheelHeldAt=i.telVolAt=i.micBusyAt=-100000;return i;}
int main(){
 In i=base(); i.volKeyAt=i.now-800; T(decide(i)==kShow);          // late F16 C08 now shows
 i=base(); i.volKeyAt=i.now-1000; T(decide(i)==kNoKey);           // unsolicited still ignored
 i=base(); i.volKeyAt=i.now-100; i.telVolAt=i.now-500; T(decide(i)==kDuringCall); // tel revert suppressed
 i=base(); i.volKeyAt=i.now-100; i.micBusy=true; i.micBusyAt=i.now-1000; T(decide(i)==kDuringCall);
 i=base(); i.volKeyAt=i.now-100; i.micBusy=true; i.micBusyAt=i.now-61000; T(decide(i)==kShow); // stale table expires
 i=base(); i.volKeyAt=i.now-100; i.kind=0x19; i.micBusy=true; i.micBusyAt=i.now; T(decide(i)==kShow); // telephone step shows
 i=base(); i.knobHeld=true; i.knobHeldAt=i.now-5000; T(decide(i)==kShow);
 printf("volume_gate %d/%d\n",n-f,n); return f?1:0;
}
