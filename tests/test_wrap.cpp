// Host-side test: J1 power-up wrap case (zero near +-180 deg)
//   g++ -std=c++11 -Wall -I../src test_wrap.cpp -o t && ./t
#include <cstdio>
#include <cmath>
#include "robstride_protocol.h"
int main(){ const RsModelLimits& L=rs_limits(RS03); int fails=0;
 // J1 case: zero saved at +3.126493, motor now reports -3.086991 after power-up
 float z=rs_zeroed_position(-3.086991f,3.126493f,ZERO_WRAP_PI,L);
 printf("J1 zeroed = %.2f deg (expect ~ +3.99)\n", z*180/RS_PI); fails+= std::fabs(z*180/RS_PI-3.99f)>0.05f;
 // command: target = zeroed + 5 deg -> raw must be actual + 5 deg, NOT a 360 deg jump
 float target=z+5*RS_PI/180; float err=rs_wrap(target-z,2*RS_PI); float raw=-3.086991f+err;
 printf("cmd raw = %.4f rad (actual -3.0870), err = %.2f deg\n", raw, err*180/RS_PI); fails+= std::fabs(err*180/RS_PI-5)>0.01f;
 printf(fails?"FAIL\n":"wrap checks passed\n"); return fails; }
