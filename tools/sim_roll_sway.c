/* Build (old pitch/roll API: drop -DNEWAPI on a pre-Dec-14 imu.c):
 *   cc -O2 -DNEWAPI -I firmware/src tools/sim_roll_sway.c firmware/src/imu.c -lm -o /tmp/sway
 *   /tmp/sway pitch roll amplitude_deg freq_hz axis_x axis_y axis_z [sensor_offset_m]
 * e.g. /tmp/sway 5 9 20 1 1 0 0.3 0.05 */
/* Roll sway sim: rotate the body back and forth about a body-fixed axis n, angle A sin(2 pi f t), on top of a rest
 * pose (pitch P, roll Q). Feeds imu_filter_update + imu_yaw_rate; prints the integrated yaw after N cycles. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "imu.h"
typedef struct { double m[3][3]; } M3;
static M3 mul(M3 a, M3 b){M3 r;for(int i=0;i<3;i++)for(int j=0;j<3;j++){r.m[i][j]=0;for(int k=0;k<3;k++)r.m[i][j]+=a.m[i][k]*b.m[k][j];}return r;}
static M3 axang(double x,double y,double z,double a){double n=sqrt(x*x+y*y+z*z);x/=n;y/=n;z/=n;double c=cos(a),s=sin(a),t=1-c;M3 r={{{t*x*x+c,t*x*y-s*z,t*x*z+s*y},{t*x*y+s*z,t*y*y+c,t*y*z-s*x},{t*x*z-s*y,t*y*z+s*x,t*z*z+c}}};return r;}
int main(int argc,char**argv){
  double P=atof(argv[1])*M_PI/180,Q=atof(argv[2])*M_PI/180,A=atof(argv[3])*M_PI/180,f=atof(argv[4]);
  double nx=atof(argv[5]),ny=atof(argv[6]),nz=atof(argv[7]); double rz=argc>8?atof(argv[8]):0; /* sensor offset from axis, m (lin. accel) */
  double nn=sqrt(nx*nx+ny*ny+nz*nz); nx/=nn;ny/=nn;nz/=nn;
  M3 R0=mul(axang(0,1,0,P),axang(1,0,0,Q));
  imu_filter_t F; imu_filter_reset(&F); imu_yaw_t Y; imu_yaw_reset(&Y);
  double yaw=0, dt=0.01; int N=(int)(60/dt);
  for(int k=0;k<=N;k++){
    double t=k*dt, ang=A*sin(2*M_PI*f*t), rate=A*2*M_PI*f*cos(2*M_PI*f*t), acc=-A*4*M_PI*M_PI*f*f*sin(2*M_PI*f*t);
    M3 R=mul(R0,axang(nx,ny,nz,ang));
    double gb[3]; for(int i=0;i<3;i++) gb[i]=R.m[2][i]; /* R^T z */
    /* linear accel of a point at r=(0,0,rz) from the axis, in body frame: alpha x r + w x (w x r); accel reads g - a */
    double w[3]={nx*rate,ny*rate,nz*rate}, al[3]={nx*acc,ny*acc,nz*acc}, r[3]={0,0,rz};
    double axr[3]={al[1]*r[2]-al[2]*r[1],al[2]*r[0]-al[0]*r[2],al[0]*r[1]-al[1]*r[0]};
    double wr[3]={w[1]*r[2]-w[2]*r[1],w[2]*r[0]-w[0]*r[2],w[0]*r[1]-w[1]*r[0]};
    double wwr[3]={w[1]*wr[2]-w[2]*wr[1],w[2]*wr[0]-w[0]*wr[2],w[0]*wr[1]-w[1]*wr[0]};
    imu_sample_t s; s.ax_g=(float)(gb[0]+(axr[0]+wwr[0])/9.81); s.ay_g=(float)(gb[1]+(axr[1]+wwr[1])/9.81); s.az_g=(float)(gb[2]+(axr[2]+wwr[2])/9.81);
    s.gx_dps=(float)(w[0]*180/M_PI); s.gy_dps=(float)(w[1]*180/M_PI); s.gz_dps=(float)(w[2]*180/M_PI);
    imu_filter_update(&F,&s);
#ifdef NEWAPI
    yaw+=imu_yaw_rate(&Y,&s)*dt;
#else
    yaw+=imu_yaw_rate(&Y,&s,F.pitch_deg,F.roll_deg)*dt;
#endif
    if(k%1000==0) printf("t=%4.0f yaw=%8.3f pitch=%6.2f roll=%6.2f\n",t,yaw,F.pitch_deg,F.roll_deg);
  }
}
