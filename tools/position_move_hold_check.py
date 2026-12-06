#!/usr/bin/env python3
"""Host-only measured shoulder hold correction and deceleration regression."""
from pathlib import Path
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[1]
CODE=r'''
#include "position_move.h"
#include "position_stop.h"
#include <cassert>
#include <iostream>
using namespace position_move;
int main(){
 for(int speed:{10,100,300})for(int da=-2;da<=2;++da)for(int db=-2;db<=2;++db){
  Goals a{2047,int16_t(1695+da),int16_t(2399+db),2047,2047,2047,2047};
  Goals b=a;b[0]+=1024;b[1]=1695;b[2]=2399;
  Limiter l;assert(l.Begin(a,b,speed,0));assert(l.Current()==a);
  auto old=a;
  for(int64_t t=10000;t<=110000000;t+=10000){
   assert(l.Advance(t));auto q=l.Current();
   for(int i=0;i<7;++i)assert(std::abs(q[i]-old[i])<=5);
   assert(std::abs(q[1]+q[2]-4094)<=std::max(1,std::abs(da+db)));
   if(t==10000 || t==1000000){
    DecelerationLimiter stop;assert(stop.Begin(l,q,t));auto prev=q;
    for(int k=1;k<=200;++k){assert(stop.Advance(t+k*10000));
     auto z=stop.Current();for(int i=0;i<7;++i)assert(std::abs(z[i]-prev[i])<=5);
     assert(std::abs(z[1]+z[2]-4094)<=l.StopCouplingLimit());prev=z;
    }assert(stop.Finished());
   }
   old=q;if(q==b)break;
  }assert(l.Current()==b);
 }
 Goals a{2047,1695,2397,2047,2047,2047,2047},b=a;b[0]+=1024;b[2]=2399;
 Limiter l;assert(l.Begin(a,b,300,0));assert(l.Current()==a);
 b[1]=1700;b[2]=2394;assert(!l.Begin(a,b,300,0));
 b[1]=1800;b[2]=2294;assert(l.Begin(a,b,300,0));
 a[2]=2410;assert(!l.Begin(a,b,300,0));
 std::cout<<"PASS measured 1695/2397, 75 hold paths, speed/increment/coupling, STOP and unsafe paths\n";
}
'''
with tempfile.TemporaryDirectory() as tmp:
    p=Path(tmp)
    (p/'test.cpp').write_text(CODE)
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I',str(ROOT/'main'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
    subprocess.run([str(p/'test')],check=True)
