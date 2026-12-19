#pragma once
// Positive angular speed turns left. Distances are from centerline to stripe.
struct LaneGuard {
  unsigned long last=0;
  int side=0,hits=0;
  float turn=0;
  constexpr void clear(unsigned long n){last=n; side=hits=0; turn=0;}
  constexpr float step(unsigned long n, unsigned long age,float l,float r,float dt){
    float width=l+r;
    if(!n || age>250 || !(l>0 && r>0 && l<35 && r<35 && width>=32 && width<=48)){
      clear(n); return 0;
    }
    float error=(l-r)*.5f;
    int sign=error>0?1:-1;
    float mag=error*sign, nearCm=l<r?l:r;
    bool active=hits>=3 && side==sign;
    if(mag<(active?3.f:4.f) || nearCm>(active?17.f:16.f)){
      clear(n); return 0;
    }
    if(n!=last){
      if(side!=sign || n-last!=1){hits=0;turn=0;}
      side=sign;last=n;
      if(hits<3)hits++;
    }
    if(hits<3)return 0;
    float demand=(mag-3.f)*.03f;
    float target=sign*(demand<.12f?demand:.12f);
    float limit=.4f*(dt<.04f?dt:.04f);
    float change=target-turn;
    turn+=change>limit?limit:(change<-limit?-limit:change);
    return turn;
  }
};
constexpr bool checkGuard(){
  LaneGuard g;
  for(int i=1;i<=5;i++)if(g.step(i,0,17,23,.02f)!=0)return false;
  if(g.step(6,0,26,14,.02f) || g.step(6,0,26,14,.02f) || g.step(7,0,26,14,.02f))return false;
  if(g.step(8,0,26,14,.02f)<=0 || g.turn>.009f)return false;
  for(int i=9;i<40;i++)if(g.step(i,0,29,11,.02f)>.12001f)return false;
  if(g.step(40,0,20,20,.02f))return false;
  g.step(41,0,14,26,.02f);g.step(42,0,14,26,.02f);
  if(g.step(43,0,14,26,.02f)>=0)return false;
  if(g.step(43,251,14,26,.02f))return false;
  return g.step(44,0,-1,-1,.02f)==0;
}
static_assert(checkGuard(),"Lane steering regression");
