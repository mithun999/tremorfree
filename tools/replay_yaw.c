/* Replay an imu_live.py CSV through the board's yaw code (firmware/src/imu.c) and print yaw at a few times.
 *   cc -O2 -I firmware/src tools/replay_yaw.c firmware/src/imu.c -lm -o /tmp/replay_yaw
 *   /tmp/replay_yaw run.csv bias_x bias_y bias_z     (raw gyro bias counts, from the "# CAL gyro_bias_raw" line)
 * Times printed are the ones of the Dec 14 stab10.csv run; edit marks[] for another run. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "imu.h"
int main(int argc, char **argv){
  FILE *f=fopen(argv[1],"r"); char line[512]; if(!f || !fgets(line,sizeof line,f)) return 1;
  int16_t bias[3]={(int16_t)atoi(argv[2]),(int16_t)atoi(argv[3]),(int16_t)atoi(argv[4])};
  imu_yaw_t y; imu_yaw_reset(&y); imu_filter_t F; imu_filter_reset(&F); double yaw=0; int on=0;
  double marks[]={60.11,150.11,170.11,190.11,230.11,300.11,330.11,520.11};
  while(fgets(line,sizeof line,f)){
    long v[18]; char *p=line; for(int i=0;i<18;i++){v[i]=strtol(p,&p,10); if(*p==',')p++;}
    long t=v[1], fl=v[2]; if(!(fl&1)){on=0; continue;}
    if(!on){imu_yaw_reset(&y); imu_filter_reset(&F); yaw=0; on=1;}
    int16_t a[3]={(int16_t)v[3],(int16_t)v[4],(int16_t)v[5]}, g[3]={(int16_t)v[6],(int16_t)v[7],(int16_t)v[8]};
    imu_sample_t s; imu_convert(a,g,bias,&s);
    imu_filter_update(&F,&s);
#ifdef OLDAPI
    yaw += -imu_yaw_rate(&y,&s,F.pitch_deg,F.roll_deg)*0.01;
#else
    yaw += -imu_yaw_rate(&y,&s)*0.01;
#endif
    for(int k=0;k<8;k++) if(fabs(t/1000.0-marks[k])<0.004) printf("%.0f:%.1f ",marks[k],yaw);
  }
  printf("\n");
}
