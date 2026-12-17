#pragma once
// Guidance routing choice (build4): hud.on line "<dev> <inst> <bmp> <mode> <scale> <dx> <dy>".
// Choice 0 both, 1 hud only, 2 cluster only (no hud.on file). Rewrite preserves other words.
#include <cstdio>
#include <cstring>
namespace hudroute {
inline int get(const char* line) {  // nullptr/empty = cluster only
    if (!line || !line[0]) return 2;
    char w1[32]={0},w2[32]={0},w3[32]={0},mode[32]={0};
    if (sscanf(line,"%31s %31s %31s %31s",w1,w2,w3,mode)<4) return 0;
    return !strcmp(mode,"hud")?1:0;
}
inline bool set(const char* line,int choice,char* out,size_t size) {
    if (choice==2) return false;  // caller unlinks hud.on
    char dev[32]="0101",inst[32]="02",bmp[32]="0",mode[32]="both",scale[32]="auto",dx[32]="0",dy[32]="0";
    if (line && line[0]) sscanf(line,"%31s %31s %31s %31s %31s %31s %31s",dev,inst,bmp,mode,scale,dx,dy);
    snprintf(out,size,"%s %s %s %s %s %s %s\n",dev,inst,bmp,choice==1?"hud":"both",scale,dx,dy);
    return true;
}
}  // namespace hudroute
