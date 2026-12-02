#include "park_shoulder_path.h"
#include <cassert>
#include <iostream>
void run(int a,int b) {
    park_shoulder::Path p;
    assert(p.Begin(a,b,1023,3071,5));
    assert(p.A()==a && p.B()==b); // no initial correction
    int prev_a=a,prev_b=b;
    for(int i=0;i<1000;++i) {
        p.Advance();
        assert(std::abs(p.A()-prev_a)<=5 && std::abs(p.B()-prev_b)<=5);
        assert(std::abs(p.A()+p.B()-4094)<=std::abs(a+b-4094)+1);
        assert((1023-a)*(p.A()-prev_a)>=0);
        assert((3071-b)*(p.B()-prev_b)>=0);
        prev_a=p.A();prev_b=p.B();
    }
    assert(p.A()==1023 && p.B()==3071);
}
int main() {
    for(int e=-12;e<=12;++e) run(2000,2094+e);
    run(3126,977);run(980,3111);run(1023,3071);run(1022,3072);
    park_shoulder::Path p;
    assert(!p.Begin(2000,2107,1023,3071,5)); // +13
    assert(!p.Begin(1020,3068,1023,3071,5)); // both increase
    assert(!p.Begin(1022,3075,1023,3071,5)); // too little travel for offset
    assert(!p.Begin(1023,3075,1023,3071,5)); // one sided alignment
    assert(!p.Begin(-1,4095,1023,3071,5));
    p.Begin(3126,977,1023,3071,5);
    std::cout<<p.A()<<","<<p.B();
    for(int i=0;i<5;++i){p.Advance();std::cout<<" -> "<<p.A()<<","<<p.B();}
    std::cout<<"\nPASS common shoulder path\n";
}
