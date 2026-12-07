// Host-side test for impedance parameter limits / parsing
//   g++ -std=c++11 -Wall -Wextra -I../src test_impedance.cpp -o t && ./t
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include "impedance.h"
int main(){
  int fails=0; const char* e;
  fails += imp_parse_name("kp 40", &e)!=IMP_KP;  fails += std::fabs(strtof(e,nullptr)-40)>1e-6f;
  fails += imp_parse_name(" KD 1", &e)!=IMP_KD;
  fails += imp_parse_name("v 5", &e)!=IMP_VEL;   fails += imp_parse_name("trq 1", &e)!=IMP_TRQ;
  fails += imp_parse_name("t -1", &e)!=IMP_TRQ;  fails += imp_parse_name("p 3", &e)!=IMP_POS;
  fails += imp_parse_name("kx 3", &e)!=IMP_COUNT; fails += imp_parse_name("k 3", &e)!=IMP_COUNT;
  ImpParams p = { 20.0f, 40.0f, 10.0f, 0.5f, 0.0f }; ImpCaps c = { 60.0f, 400.0f, 60.0f, 3.0f, 4.0f };
  fails += imp_set(p, IMP_KP, 1000.0f, c)!=c.kp_max;   fails += imp_set(p, IMP_KP, -5.0f, c)!=0.0f;
  fails += imp_set(p, IMP_KD, 0.7f, c)!=0.7f;          fails += p.kd!=0.7f;
  fails += imp_set(p, IMP_TRQ, -99.0f, c)!=-c.t_max;   fails += imp_set(p, IMP_VEL, 0.0f, c)!=1.0f;
  fails += imp_get(p, IMP_KD)!=0.7f;
  fails += imp_parse_name("a 30", &e)!=IMP_ACC;  fails += imp_parse_name("acc 30", &e)!=IMP_ACC;
  fails += imp_set(p, IMP_ACC, 9999.0f, c)!=400.0f; fails += imp_set(p, IMP_ACC, 0.0f, c)!=1.0f;
  // profile: 0 -> 1 rad, vmax 0.5 rad/s, amax 1 rad/s^2, 10 ms steps
  { float pos=0, vel=0, vpeak=0, prev_v=0, max_dv=0; int n=0; bool over=false;
    while (n < 2000 && !(pos==1.0f && vel==0.0f)) {
      imp_profile_step(pos, vel, 1.0f, 0.5f, 1.0f, 0.01f); ++n;
      if (vel>vpeak) vpeak=vel;
      if (pos>1.0f+1e-4f) over=true;
      float dv=std::fabs(vel-prev_v); if (dv>max_dv) max_dv=dv; prev_v=vel; }
    printf("profile: arrived in %d steps (%.2f s), vpeak=%.3f, max dv/step=%.4f, overshoot=%d\n", n, n*0.01, vpeak, max_dv, over);
    fails += !(pos==1.0f && vel==0.0f); fails += vpeak>0.5001f; fails += max_dv>0.0201f; fails += over;
    fails += n<240 || n>290;   // ideal trapezoid: 0.5+1.5+0.5 = 2.5 s
    // goal reversed mid-move: must slow down gently, never jump
    pos=0; vel=0; prev_v=0; max_dv=0;
    for (int k=0;k<100;++k) imp_profile_step(pos, vel, 1.0f, 0.5f, 1.0f, 0.01f);
    prev_v=vel;
    for (int k=0;k<1000;++k){ imp_profile_step(pos, vel, 0.0f, 0.5f, 1.0f, 0.01f);
      float dv=std::fabs(vel-prev_v); if (dv>max_dv) max_dv=dv; prev_v=vel; }
    printf("reverse: end pos=%.4f vel=%.4f max dv/step=%.4f\n", pos, vel, max_dv);
    fails += !(pos==0.0f && vel==0.0f); fails += max_dv>0.0201f;
  }
  printf(fails? "%d FAILED\n":"all impedance checks passed\n", fails); return fails;
}
