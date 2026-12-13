// Windows x64 bridge. The board and simulator compile the same FK and IK.
#include "../../Kinematics.h"
#include "../../MotionParameters.h"
#include <mujoco/mujoco.h>
#include <cmath>
#include <cstdio>
#include <algorithm>
using namespace arm;
#define API extern "C" __declspec(dllexport)

namespace {
constexpr double RAD = 3.14159265358979323846 / 180.0;
mjModel* m = nullptr;
mjData* d = nullptr;
mjData* probe = nullptr;
Reference ref = {{}, {1,1,1,1}, 1};
double demand[6], speed[6];
double clamp(double x, double limit) {return std::max(-limit,std::min(limit,x));}
Pose pose(const double* q) {
  Pose p = {};
  for(int i=0;i<4;i++) p.deg[i]=float(q[i]);
  return p;
}
}

API void Shutdown() {
  if(probe) mj_deleteData(probe);
  if(d) mj_deleteData(d);
  if(m) mj_deleteModel(m);
  probe=nullptr; d=nullptr; m=nullptr;
}
API int Init(const char* xml, char* error, int size) {
  Shutdown();
  if (mj_version()!=mjVERSION_HEADER) {std::snprintf(error,size,"MuJoCo ABI mismatch");return 0;}
  mjSpec* spec=mj_parseXMLString(xml,nullptr,error,size);
  if (!spec) return 0;
  m=mj_compile(spec,nullptr);
  if(!m) std::snprintf(error,size,"%s",mjs_getError(spec));
  mj_deleteSpec(spec);
  if(!m) return 0;
  if(m->nq!=6 || m->nv!=6 || m->nsite!=1 || m->nkey!=1 || std::abs(m->opt.timestep-.002)>1e-8) {
    std::snprintf(error,size,"Invalid arm model"); Shutdown();return 0;
  }
  if(!m->jnt_limited[0] || std::abs(m->jnt_range[0]/RAD-BASE_MIN_DEG)>.001 ||
     std::abs(m->jnt_range[1]/RAD-BASE_MAX_DEG)>.001) {
    std::snprintf(error,size,"J1 limits mismatch in Arm.xml"); Shutdown();return 0;
  }
  for(int i=0;i<4;i++)ref.sensor[i]=float(m->qpos0[i]/RAD);
  d=mj_makeData(m);
  probe=mj_makeData(m);
  if(!d || !probe){ Shutdown();return 0; }
  mj_resetDataKeyframe(m,d,0);
  for(int i=0;i<6;i++) { demand[i]=d->qpos[i];speed[i]=0; }
  mj_forward(m,d);return mj_version();
}
// In Arm.xml the arm geoms collide only with the table. Evaluate candidate
// poses separately so path checks never advance or reset the live simulation.
API int TableContact(const double* q) {
  if(!probe) return -1;
  for(int i=0;i<4;i++)probe->qpos[i]=q[i]*RAD;
  probe->qpos[4]=probe->qpos[5]=.017*(1-std::clamp(q[4],0.0,90.0)/90);
  mj_fwdPosition(m,probe);
  return probe->ncon;
}
API void FK(const double* q, double* points) {
  Tool p[AXES];linkPositions(pose(q),ref,p);
  for(int i=0;i<AXES;i++) {
    points[3*i]=p[i].x;points[3*i+1]=p[i].y;points[3*i+2]=p[i].z;
  }
}
API int IK(const double* xyz,const double* current,double* q) {
  Pose out={};
  Tool t={float(xyz[0]),float(xyz[1]),float(xyz[2])};
  auto result=solvePosition(t,pose(current),ref,out);
  if(result==IkResult::Solved)for(int i=0;i<4;i++)q[i]=out.deg[i];
  return int(result);
}
// An offline run starts once from a measured pose at rest. Subsequent samples
// drive the model with controller setpoints only, never with measured positions.
API void ResetRun(const double* q) {
  mj_resetDataKeyframe(m,d,0);
  for(int i=0;i<4;i++)d->qpos[i]=q[i]*RAD;
  d->qpos[4]=d->qpos[5]=.017*(1-std::clamp(q[4],0.0,90.0)/90);
  for(int i=0;i<6;i++) { demand[i]=d->qpos[i];speed[i]=0; }
  mj_forward(m,d);
}
API void CalibratedFK(const double* q,const double* calibration,double* points) {
  Reference r={};
  for(int i=0;i<4;i++) {
    r.sensor[i]=float(calibration[i]); r.direction[i]=int8_t(calibration[i+4]);
  }
  r.upright=uint8_t(calibration[8]);
  Tool p[AXES];linkPositions(pose(q),r,p);
  for(int i=0;i<AXES;i++) {
    points[3*i]=p[i].x;points[3*i+1]=p[i].y;points[3*i+2]=p[i].z;
  }
}
// Approximate torque-limited servos, not measured PWM-to-torque curves.
static int advance(const double* goal,double* actual,double* xyz,int steps,bool profiled) {
  const double limit[]={1.5,1.8,1.4,.85,3,3};
  const double kp[]={9,15,9,4,190,190}, kd[]={.48,.67,.29,.15,2.4,2.4};
  int contacts=0;
  for(int k=0;k<steps;k++){
    const double dt=m->opt.timestep;
    for(int i=0;i<6;i++){
      double target=i<4?goal[i]*RAD:.017*(1-std::clamp(goal[4],0.0,90.0)/90);
      double vmax=i<4?axisSpeed(i)*RAD:.046;
      double acc=i<4?(i==0?BASE_ACCEL_DEG_S2:320.0)*RAD:.35;
      double e=target-demand[i];
      if(i==0)vmax=baseSpeedLimit(float(demand[i]/RAD),e>0?1:-1)*RAD;
      double v=std::copysign(std::min(vmax,std::sqrt(2*acc*std::abs(e))),e);
      speed[i]+=clamp(v-speed[i],acc*dt);
      // Firmware setpoints already contain the path profile. Do not plan it twice.
      if((profiled && i<4) || (std::abs(e)<=std::abs(speed[i]*dt) && speed[i]*e>=0)) {demand[i]=target; speed[i]=0;}
      else demand[i]+=speed[i]*dt;
      d->qfrc_applied[i]=clamp(d->qfrc_bias[i]+kp[i]*(demand[i]-d->qpos[i])-kd[i]*d->qvel[i],limit[i]);
    }
    mj_step(m,d);
    contacts=std::max(contacts,d->ncon);
  }
  mj_forward(m,d);
  for(int i=0;i<4;i++)actual[i]=d->qpos[i]/RAD;
  actual[4]=90*(1-(d->qpos[4]+d->qpos[5])/.034);
  for(int i=0;i<3;i++)xyz[i]=1000*d->site_xpos[i];
  return std::max(contacts,d->ncon);
}
API int Step(const double* goal,double* actual,double* xyz) {
  return advance(goal,actual,xyz,10,false);
}
API int AdvanceRun(const double* goal,double* actual,double* xyz,int steps,int profiled) {
  return advance(goal,actual,xyz,steps,profiled!=0);
}
