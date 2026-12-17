#include "hud_route.hpp"
#include <cstdio>
#include <cstring>
static int n=0,f=0;
#define T(c) do{++n;if(!(c)){++f;printf("FAIL %d\n",__LINE__);}}while(0)
int main(){
 char out[128];
 T(hudroute::get(nullptr)==2); T(hudroute::get("")==2);
 T(hudroute::get("0101 02 0 both auto 0 0\n")==0);
 T(hudroute::get("0101 02 1 hud 80 3 -2\n")==1);
 T(hudroute::get("0101 02 0\n")==0);
 T(hudroute::set("",1,out,sizeof out)&&!strcmp(out,"0101 02 0 hud auto 0 0\n"));
 T(hudroute::set("0101 02 1 both 80 3 -2\n",1,out,sizeof out)&&!strcmp(out,"0101 02 1 hud 80 3 -2\n"));
 T(hudroute::set("0101 02 1 hud 80 3 -2\n",0,out,sizeof out)&&!strcmp(out,"0101 02 1 both 80 3 -2\n"));
 T(!hudroute::set("0101 02 0 hud auto 0 0\n",2,out,sizeof out));
 printf("hud_route %d/%d\n",n-f,n); return f?1:0;
}
