#pragma once
namespace rws_native_planning::detail { inline const char* cudaSeedKernel=R"RWSCUDA(
struct IKDiagnostics {
 double initial_pos_err, initial_rot_err, best_pos_err, best_rot_err, final_pos_err, final_rot_err;
 int best_iter, clamp_mask, clamp_count, tiny_pivot, nan_inf, final_worse;
};
// Isolated diagnostic: one actual-model DLS IK seed per CUDA thread.
extern "C" __global__ void seed_ik(const double* fixed,const double* axes,const double* weights,const double* offsets,const int* movable,int K,
 const double* base,const double* tool,const double* lower,const double* upper,const double* goal,const double* seed,int count,int iterations,double posTolerance,double rotTolerance,double* output,int* good,IKDiagnostics* diagnostics) {
 int idx=blockDim.x*blockIdx.x+threadIdx.x;if(idx>=count)return;
 double q[6],best_q[6];for(int i=0;i<6;i++)q[i]=best_q[i]=seed[idx*6+i];bool ok=false;IKDiagnostics d={0};double bestTotal=1e300,initialTotal=0,finalTotal=1e300;int lastClamp=0;double lambda=1e-4;
 for(int it=0;it<=iterations;it++) {
  double R[9],p[3],J[36]={0},O[36],U[36];
  for(int i=0;i<3;i++){p[i]=base[i*4+3];for(int j=0;j<3;j++)R[i*3+j]=base[i*4+j];}
  int M=0;
  for(int k=0;k<K;k++) {
   const double* F=fixed+k*16;double next[9];
   for(int i=0;i<3;i++){for(int j=0;j<3;j++)p[i]+=R[i*3+j]*F[j*4+3];for(int j=0;j<3;j++){next[i*3+j]=0;for(int a=0;a<3;a++)next[i*3+j]+=R[i*3+a]*F[a*4+j];}}
   for(int i=0;i<9;i++)R[i]=next[i];
   if(movable[k]) {
    const double* axis=axes+3*k;double angle=offsets[k];for(int c=0;c<6;c++)angle+=weights[k*6+c]*q[c];double sn=sin(angle),cs=cos(angle);double rot[9];
    for(int i=0;i<3;i++){O[k*3+i]=p[i];U[k*3+i]=0;for(int j=0;j<3;j++)U[k*3+i]+=R[i*3+j]*axis[j];}
    double skew[9]={0,-axis[2],axis[1],axis[2],0,-axis[0],-axis[1],axis[0],0};
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)rot[i*3+j]=(i==j?cs:0)+(1-cs)*axis[i]*axis[j]+sn*skew[i*3+j];
    for(int i=0;i<3;i++)for(int j=0;j<3;j++){next[i*3+j]=0;for(int a=0;a<3;a++)next[i*3+j]+=R[i*3+a]*rot[a*3+j];}
    for(int i=0;i<9;i++)R[i]=next[i];
   }
  }
  double next[9];for(int i=0;i<3;i++){for(int j=0;j<3;j++)p[i]+=R[i*3+j]*tool[j*4+3];for(int j=0;j<3;j++){next[i*3+j]=0;for(int a=0;a<3;a++)next[i*3+j]+=R[i*3+a]*tool[a*4+j];}}for(int i=0;i<9;i++)R[i]=next[i];
  double e[6],rr[9];const double* g=goal+16*idx;
  for(int i=0;i<3;i++){e[i]=g[i*4+3]-p[i];for(int j=0;j<3;j++){rr[i*3+j]=0;for(int a=0;a<3;a++)rr[i*3+j]+=g[i*4+a]*R[j*3+a];}}
  double vee[3]={(rr[7]-rr[5])*.5,(rr[2]-rr[6])*.5,(rr[3]-rr[1])*.5};double sn=sqrt(vee[0]*vee[0]+vee[1]*vee[1]+vee[2]*vee[2]);double cs=fmax(-1.,fmin(1.,(rr[0]+rr[4]+rr[8]-1)*.5));double angle=atan2(sn,cs);
  if(cs<-.999999) {
   int a=0;for(int i=1;i<3;i++)if(rr[i*3+i]>rr[a*3+a])a=i;
   double axis[3]={0,0,0};axis[a]=sqrt(fmax(0.,(rr[a*3+a]+1)*.5));
   for(int i=0;i<3;i++)if(i!=a)axis[i]=(rr[i*3+a]+rr[a*3+i])/fmax(4*axis[a],1e-12);
   double norm=sqrt(axis[0]*axis[0]+axis[1]*axis[1]+axis[2]*axis[2]);
   double sign=axis[0]*vee[0]+axis[1]*vee[1]+axis[2]*vee[2]<0?-1:1;
   for(int i=0;i<3;i++)e[i+3]=sign*axis[i]*angle/fmax(norm,1e-12);
  } else for(int i=0;i<3;i++)e[i+3]=vee[i]*angle/fmax(sn,1e-12);
   double pos=sqrt(e[0]*e[0]+e[1]*e[1]+e[2]*e[2]);
   double total=pos+angle; if(it==0){d.initial_pos_err=pos;d.initial_rot_err=angle;initialTotal=total;} if(isfinite(total)&&total<bestTotal){bestTotal=total;d.best_pos_err=pos;d.best_rot_err=angle;d.best_iter=it;for(int c=0;c<6;c++)best_q[c]=q[c];}
   finalTotal=total;d.final_pos_err=pos;d.final_rot_err=angle;if(!isfinite(total))d.nan_inf=1;
  if(pos<=posTolerance&&angle<=rotTolerance){ok=true;break;}if(it==iterations){ok=pos<=posTolerance&&angle<=rotTolerance;break;}
  for(int k=0;k<K;k++)if(movable[k]) {
   double d[3]={p[0]-O[3*k],p[1]-O[3*k+1],p[2]-O[3*k+2]},v[6];double* a=U+3*k;
   v[0]=a[1]*d[2]-a[2]*d[1];v[1]=a[2]*d[0]-a[0]*d[2];v[2]=a[0]*d[1]-a[1]*d[0];for(int i=0;i<3;i++)v[i+3]=a[i];
   for(int r=0;r<6;r++)for(int c=0;c<6;c++)J[r*6+c]+=v[r]*weights[k*6+c];
  }
   // Active-set: freeze a joint at a hard limit when the current residual
   // still asks it to move through the wall.  This keeps the remaining
   // columns available to reduce the Cartesian residual.
   for(int c=0;c<6;c++) if((q[c]<=lower[c]+1e-12)||(q[c]>=upper[c]-1e-12)) {
    double g=0;for(int r=0;r<6;r++)g+=J[r*6+c]*e[r];
    if((q[c]<=lower[c]+1e-12&&g<0)||(q[c]>=upper[c]-1e-12&&g>0))for(int r=0;r<6;r++)J[r*6+c]=0;
   }
   double mat[42];for(int i=0;i<6;i++){for(int j=0;j<6;j++){double z=i==j?lambda:0;for(int a=0;a<6;a++)z+=J[i*6+a]*J[j*6+a];mat[i*7+j]=z;}mat[i*7+6]=e[i];}
  for(int c=0;c<6;c++) {
   int pivot=c;for(int r=c+1;r<6;r++)if(fabs(mat[r*7+c])>fabs(mat[pivot*7+c]))pivot=r;
   if(pivot!=c)for(int a=c;a<7;a++){double z=mat[c*7+a];mat[c*7+a]=mat[pivot*7+a];mat[pivot*7+a]=z;}
    double div=mat[c*7+c];if(fabs(div)<1e-9){d.tiny_pivot=1;div=(div<0?-1e-9:1e-9);}for(int a=c;a<7;a++)mat[c*7+a]/=div;
   for(int r=0;r<6;r++)if(r!=c){double scale=mat[r*7+c];for(int a=c;a<7;a++)mat[r*7+a]-=scale*mat[c*7+a];}
  }
   double step[6],maxStep=0;for(int c=0;c<6;c++){step[c]=0;for(int r=0;r<6;r++)step[c]+=J[r*6+c]*mat[r*7+6];maxStep=fmax(maxStep,fabs(step[c]));}double scale=maxStep>.25?.25/maxStep:1.;double currentErr=pos+.1*angle;bool improved=(currentErr<=bestTotal);for(int c=0;c<6;c++){double proposed=q[c]+scale*step[c],clamped=fmax(lower[c],fmin(upper[c],proposed));if(clamped!=proposed){lastClamp|=1<<c;d.clamp_count++;}q[c]=clamped;}if(improved)lambda=fmax(1e-7,lambda*.3);else lambda=fmin(1e-1,lambda*5.0);
   d.clamp_mask=lastClamp;
 }
 for(int i=0;i<6;i++)output[idx*6+i]=best_q[i];d.final_worse=finalTotal>initialTotal;if(diagnostics)diagnostics[idx]=d;good[idx]=ok?1:((isfinite(bestTotal)&&d.best_pos_err<=.02&&d.best_rot_err<=.2)?2:0);
}
// Batched actual-tree FK for independent arm and workpiece chains (up to 16 DOF).
__device__ void coordinated_mul(double* a,const double* b) {
 double c[16];for(int i=0;i<4;i++)for(int j=0;j<4;j++){
 c[4*i+j]=0;for(int k=0;k<4;k++)c[4*i+j]+=a[4*i+k]*b[4*k+j];}
 for(int i=0;i<16;i++)a[i]=c[i];
}
extern "C" __global__ void coordinated_fk(const double* entries,const double* base,
 int split,int links,int dofs,const double* coordinates,int count,double* output) {
 int idx=blockIdx.x*blockDim.x+threadIdx.x;if(idx>=count)return;
 for(int branch=0;branch<2;branch++) {
  double pose[16];for(int i=0;i<16;i++)pose[i]=base[i];
  for(int k=branch?split:0;k<(branch?links:split);k++) {
   const double* e=entries+37*k;coordinated_mul(pose,e);
   int type=(int)e[35],joint=(int)e[36];
   if(type) {
    double q=coordinates[idx*dofs+joint],t[16]={0};for(int i=0;i<4;i++)t[5*i]=1;
    const double* axis=e+32;
    if(type==2)for(int i=0;i<3;i++)t[4*i+3]=q*axis[i];
    else {double sn=sin(q),cs=cos(q),skew[9]={0,-axis[2],axis[1],axis[2],0,-axis[0],-axis[1],axis[0],0};
     for(int i=0;i<3;i++)for(int j=0;j<3;j++)t[4*i+j]=(i==j?cs:0)+(1-cs)*axis[i]*axis[j]+sn*skew[3*i+j];}
    coordinated_mul(pose,t);
   }
   coordinated_mul(pose,e+16);
  }
  for(int i=0;i<16;i++)output[idx*32+branch*16+i]=pose[i];
 }
}
)RWSCUDA"; }
