// Host-side test for motion / enable / parameter frames
//   g++ -std=c++11 -Wall -Wextra -I../src test_motion.cpp -o t && ./t
#include <cstdio>
#include <cmath>
#include "robstride_protocol.h"
int main(){
  int fails=0; const RsModelLimits& L=rs_limits(RS03); CanFrame f;
  rs_build_motion(1, 0.0f, 0.0f, 30.0f, 1.5f, 0.0f, L, f);
  unsigned p=(f.data[0]<<8)|f.data[1], v=(f.data[2]<<8)|f.data[3], kp=(f.data[4]<<8)|f.data[5], kd=(f.data[6]<<8)|f.data[7];
  printf("id=0x%08X type=%u tff16=%u motor=%u | pos16=%u vel16=%u kp16=%u kd16=%u\n", f.id, rs_id_type(f.id), (f.id>>8)&0xFFFF, f.id&0xFF, p,v,kp,kd);
  fails += !(rs_id_type(f.id)==1 && (f.id&0xFF)==1 && p==32768 && v==32768 && ((f.id>>8)&0xFFFF)==32768);
  fails += std::fabs(kp*5000.0/65535-30)>0.1; fails += std::fabs(kd*100.0/65535-1.5)>0.01;
  rs_build_param_write_u8(0xFD, 2, RS_PARAM_RUN_MODE, 0, f);
  printf("param id=0x%08X data=%02X %02X %02X %02X %02X\n", f.id, f.data[0],f.data[1],f.data[2],f.data[3],f.data[4]);
  fails += !(f.id==0x1200FD02u && f.data[0]==0x05 && f.data[1]==0x70);
  rs_build_enable(0xFD,1,f); fails += !(f.id==0x0300FD01u);
  printf(fails? "%d FAILED\n":"all MIT/param/enable checks passed\n", fails); return fails;
}
