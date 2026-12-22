#!/usr/bin/env python3
"""0614-3 centralized multi-UAV graph with L3 MEMS preintegration.

156: Pose3/velocity + raw /zh_origin IMU preintegration, only one prior at the
GNSS-cut window start. 153/154: variable ENU positions, GNSS quality priors and
weak acceleration smoothness. UWB links are added in staged ablations.
"""
import argparse, glob, math, os
from pathlib import Path
import gtsam
import numpy as np
import rosbag
from scipy.optimize import least_squares

ROOT=Path('/home/whysad/实验数据处理')
EXT=Path('/media/whysad/Lenovo1/260614铜官窑实验/extracted_9bags')
BAG=ROOT/'prepared_bags/l3_mems_imu_with_156_3_gnss_range_nav_kf_input.bag'
TRUTH_NAV=ROOT/'nav_outputs/1784029182nav.txt'
NODES=(153,154,156); ID_NODE={0:154,1:153,2:156,3:155}
STATIC_155=(28.453392189,112.811279669,34.7828)
T_NED_ENU=np.array([[0.,1.,0.],[1.,0.,0.],[0.,0.,-1.]])

def ecef(b):
 lat,lon,h=np.asarray(b).T; e2=6.69437999014e-3; n=6378137/np.sqrt(1-e2*np.sin(lat)**2)
 return np.c_[(n+h)*np.cos(lat)*np.cos(lon),(n+h)*np.cos(lat)*np.sin(lon),(n*(1-e2)+h)*np.sin(lat)]
def enu_fn(origin):
 lat,lon,_=origin;s,c=np.sin(lat),np.cos(lat);R=np.array([[-np.sin(lon),np.cos(lon),0],[-s*np.cos(lon),-s*np.sin(lon),c],[c*np.cos(lon),c*np.sin(lon),s]])
 o=ecef(np.asarray(origin)[None,:])[0]
 return lambda b:(ecef(np.asarray(b).reshape(-1,3))-o)@R.T
def interp(t,ts,x):return np.column_stack([np.interp(t,ts,x[:,j]) for j in range(x.shape[1])])
def load_nav(path):
 a=np.loadtxt(path);return a

def load_node(node):
 p=glob.glob(str(EXT/f'{node}-3_uwb_imu_gnss_20260614.bag'))[0]; gt=[];gu=[];blh=[];status=[];rr=[]
 with rosbag.Bag(p) as b:
  for topic,m,s in b.read_messages(topics=['/gnss_origin','/uwb']):
   d=m.data
   if topic=='/gnss_origin' and len(d)>=7:
    gt.append(s.to_sec());gu.append(float(d[6]));blh.append([math.radians(d[3]),math.radians(d[2]),float(d[4])]);status.append(int(round(d[1])))
   elif topic=='/uwb' and len(d)>=11:
    for j in range(min(int(round(d[5])),(len(d)-6)//5)):
     k=6+5*j;peer=int(round(d[k]));z=float(d[k+2])
     if peer in ID_NODE and 1<z<300:rr.append([s.to_sec(),peer,z])
 gt=np.asarray(gt);gu=np.asarray(gu);blh=np.asarray(blh);status=np.asarray(status);order=np.argsort(gt)
 gt,gu,blh,status=gt[order],gu[order],blh[order],status[order]
 return {'bag_t':gt,'t_utc':gu,'blh':blh,'status':status,'ranges':np.asarray(rr)}
def status_at(t,tr):return tr['status'][np.clip(np.searchsorted(tr['t'],t,side='right')-1,0,len(tr['t'])-1)]
def nodekey(n,i):return gtsam.symbol(chr(ord('c')+NODES.index(n)),int(i))
def posekey(i):return gtsam.symbol('x',int(i))
def velkey(i):return gtsam.symbol('v',int(i))
def rpy_quat(row):
 r,p,y=np.radians(row[5:8])/2; cr,sr=np.cos(r),np.sin(r);cp,sp=np.cos(p),np.sin(p);cy,sy=np.cos(y),np.sin(y)
 return np.array([cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy])
def pose_init(row,enu):
 q=rpy_quat(row);w,x,y,z=q;R=np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
 blh=np.array([[math.radians(row[11]),math.radians(row[12]),row[13]]]);pos=enu(blh)[0]
 return gtsam.Pose3(gtsam.Rot3(T_NED_ENU@R),gtsam.Point3(*pos)),T_NED_ENU@row[8:11]
def get_weights(t,t0,dt,n):
 x=(t-t0)/dt;i=max(0,min(n-2,int(np.floor(x))));a=max(0.,min(1.,x-i));return [(i,1-a),(i+1,a)]
POSE_KEYS=set()

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--start',type=float,default=721);ap.add_argument('--duration',type=float,default=120);ap.add_argument('--dt',type=float,default=1);ap.add_argument('--gnss-cut',type=float,default=300);ap.add_argument('--out',default='/tmp/uwb_multirobot_0614_3_imu');ap.add_argument('--range-sigma',type=float,default=5);ap.add_argument('--huber-k',type=float,default=2.5);ap.add_argument('--range-gate',type=float,default=12);ap.add_argument('--single-sigma',type=float,default=8);ap.add_argument('--seed-nav',default=None);ap.add_argument('--modes',default='imu,156_to_153,153_to_156,156_to_154,154_to_156,156_out,156_in,peers,no_static,direct,anchor,step,full');args=ap.parse_args()
 if args.seed_nav is None:
  candidates=[str(ROOT/'reports/multi_0614_3/p0.txt')] if (ROOT/'reports/multi_0614_3/p0.txt').exists() else glob.glob('/tmp/uwb_multirobot_baseline_0614_3_full/*nav.txt')
  if not candidates:raise FileNotFoundError('No P0 seed nav.txt found. Run the P0 replay or pass --seed-nav.')
  args.seed_nav=max(candidates,key=os.path.getmtime)
 out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
 truth_nav=load_nav(TRUTH_NAV);nt=truth_nav[:,2];tb=np.c_[np.radians(truth_nav[:,11:13]),truth_nav[:,13]]
 nav=load_nav(args.seed_nav);ns=nav[:,2]
 # L3 /gnss UTC maps nav clock to sortie UTC.
 l3_t=[];l3_utc=[]
 with rosbag.Bag(str(BAG)) as b:
  for _,m,_ in b.read_messages(topics=['/gnss_origin']):l3_t.append(float(m.data[0]));l3_utc.append(float(m.data[6]))
 l3_t=np.asarray(l3_t);l3_utc=np.asarray(l3_utc); truth_utc0=float(np.interp(nt[0],l3_t,l3_utc));t0=nt[0]+args.start;t1=t0+args.duration
 tracks={n:load_node(n) for n in NODES};enu=enu_fn(tracks[156]['blh'][0])
 for tr in tracks.values():tr['t']=np.interp(tr['t_utc'],l3_utc,l3_t);tr['xyz']=enu(tr['blh'])
 static=enu(np.array([[*np.radians(STATIC_155[:2]),STATIC_155[2]]]))[0]
 times=t0+np.arange(int(round(args.duration/args.dt))+1)*args.dt;N=len(times)
 if times[0]<ns[0] or times[-1]>min(ns[-1],nt[-1]):
  raise ValueError('Window outside P0/reference support. Use multi_robot_full.py for the complete common interval.')
 # Calibrate only on pre-window epochs where both moving receivers/peers are RTK fixed.
 samples={}
 for src,tr in tracks.items():
  for stamp,peer,z in tr['ranges']:
   utc=float(np.interp(stamp,tr['bag_t'],tr['t_utc']));tu=float(np.interp(utc,l3_utc,l3_t));dst=ID_NODE[int(peer)]
   if tu>min(t0-10,ns[0]+args.gnss_cut-1):continue
   pa=interp([tu],tr['t'],tr['xyz'])[0];sa=int(status_at([tu],tr))
   if dst==155:pb=static;sb=4
   else:pb=interp([tu],tracks[dst]['t'],tracks[dst]['xyz'])[0];sb=int(status_at([tu],tracks[dst]))
   if sa==4 and sb==4:
    dv=pb-pa;d=np.linalg.norm(dv);samples.setdefault((src,dst),[]).append([z-d,*dv/max(d,1e-6)])
 cal={}
 for lk,v in samples.items():
  a=np.asarray(v);X=np.c_[np.ones(len(a)),a[:,1:]];fit=least_squares(lambda q:X@q-a[:,0],np.zeros(4),loss='soft_l1',f_scale=.5)
  if len(a)<30 or np.linalg.cond(X)>100 or np.linalg.norm(fit.x[1:])>8:fit.x=np.r_[np.median(a[:,0]),np.zeros(3)]
  cal[lk]=fit.x
 print('window',args.start,args.start+args.duration,'calibrated links',{str(k):(len(samples[k]),np.round(v,2).tolist()) for k,v in cal.items()})
 # Strictly no 156 GNSS factors within this post-cut test window. Use P0 nav only as
 # an initial-value seed and one broad state prior at the first window node.
 init=gtsam.Values();base=gtsam.NonlinearFactorGraph();POSE_KEYS={posekey(i) for i in range(N)}
 # P0 supplies the first prior, initial guesses and the legacy innovation gate. The graph has
 # no P0-derived measurement factors after the test-window boundary.
 ekf_rows=np.array([nav[np.argmin(abs(ns-t))] for t in times])
 for i,row in enumerate(ekf_rows):
  pose,vel=pose_init(row,enu);init.insert(posekey(i),pose);init.insert(velkey(i),vel)
 seed_xyz=np.array([np.asarray(init.atPose3(posekey(i)).translation()) for i in range(N)])
 pose0=init.atPose3(posekey(0)); vel0=init.atVector(velkey(0))
 base.add(gtsam.PriorFactorPose3(posekey(0),pose0,gtsam.noiseModel.Diagonal.Sigmas(np.r_[np.full(3,math.radians(5)),np.full(3,5.)])))
 base.add(gtsam.PriorFactorVector(velkey(0),vel0,gtsam.noiseModel.Isotropic.Sigma(3,2.0)))
 # Match the original P0 protocol by retaining 156 GNSS observations only
 # before the configured cutoff. The post-cut graph has none of these factors.
 gnss156=status_at(times,tracks[156])
 gnss_count=0
 for i,t in enumerate(times):
  if t >= ns[0]+args.gnss_cut-1:continue
  p=interp([t],tracks[156]['t'],tracks[156]['xyz'])[0]
  sig=.5 if gnss156[i]==4 else args.single_sigma
  base.add(gtsam.PriorFactorPose3(posekey(i),gtsam.Pose3(init.atPose3(posekey(i)).rotation(),gtsam.Point3(*p)),gtsam.noiseModel.Diagonal.Sigmas(np.r_[np.full(3,math.radians(1e6)),np.full(3,sig)])))
  gnss_count+=1
 bias=gtsam.imuBias.ConstantBias(np.zeros(3),np.zeros(3));B=gtsam.symbol('b',0);init.insert(B,bias)
 base.add(gtsam.PriorFactorConstantBias(B,bias,gtsam.noiseModel.Diagonal.Sigmas(np.r_[np.full(3,.1),np.full(3,.01)])))
 # Exogenous moving-anchor coordinates: GNSS status changes weight, no 156 GNSS after t0.
 for n in (153,154):
  tr=tracks[n];p=interp(times,tr['t'],tr['xyz']);st=status_at(times,tr)
  for i in range(N):
   k=nodekey(n,i);init.insert(k,gtsam.Point3(*p[i]));sig=.25 if st[i]==4 else args.single_sigma
   base.add(gtsam.PriorFactorPoint3(k,gtsam.Point3(*p[i]),gtsam.noiseModel.Isotropic.Sigma(3,sig)))
  model=gtsam.noiseModel.Isotropic.Sigma(3,4.0)
  for i in range(1,N-1):
   ks=[nodekey(n,i-1),nodekey(n,i),nodekey(n,i+1)]
   def smooth(this,vals,jacs,_ks=ks):
    a=np.asarray(vals.atPoint3(_ks[0]));b=np.asarray(vals.atPoint3(_ks[1]));c=np.asarray(vals.atPoint3(_ks[2]))
    if jacs is not None:jacs[0]=np.eye(3);jacs[1]=-2*np.eye(3);jacs[2]=np.eye(3)
    return a-2*b+c
   base.add(gtsam.CustomFactor(model,ks,smooth))
 # 156 IMU preintegration from 200 Hz L3 MEMS stream.
 imu_t=[];imu=[]
 with rosbag.Bag(str(BAG)) as b:
  for _,m,_ in b.read_messages(topics=['/zh_origin']):
   d=m.data
   if len(d)>=8 and t0-1<=float(d[0])<=t1+1:imu_t.append(float(d[0]));imu.append(np.asarray(d[2:8],float))
 imu_t=np.asarray(imu_t);imu=np.asarray(imu);ordr=np.argsort(imu_t);imu_t,imu=imu_t[ordr],imu[ordr]
 params=gtsam.PreintegrationParams.MakeSharedU(9.81);params.setGyroscopeCovariance(np.eye(3)*.01**2);params.setAccelerometerCovariance(np.eye(3)*.1**2);params.setIntegrationCovariance(np.eye(3)*1e-8)
 for i in range(N-1):
  pim=gtsam.PreintegratedImuMeasurements(params,bias);a,b=times[i],times[i+1];ix=np.where((imu_t>=a)&(imu_t<b))[0]
  for j in ix:
   dt=1/200.;pim.integrateMeasurement(imu[j,3:6]/dt,imu[j,0:3]/dt,dt)
  base.add(gtsam.ImuFactor(posekey(i),velkey(i),posekey(i+1),velkey(i+1),B,pim))
 # Range records and graph variants: direct 156-only, anchored peers, full network.
 records=[]
 for src,tr in tracks.items():
  for stamp,peer,z in tr['ranges']:
   utc=float(np.interp(stamp,tr['bag_t'],tr['t_utc']));tu=float(np.interp(utc,l3_utc,l3_t));dst=ID_NODE[int(peer)]
   if t0<=tu<=t1 and (src,dst) in cal:records.append((tu,src,dst,float(z),cal[(src,dst)]))
 # Gate gross range outliers using an independent-to-graph reference path:
 # P0 seed for 156 and contemporaneous GNSS tracks for 153/154.
 def ref_pos(n,tu):
  if n==155:return static
  if n==156:return interp([tu],times,seed_xyz)[0]
  return interp([tu],tracks[n]['t'],tracks[n]['xyz'])[0]
 gated=[];gate_reject=[]
 for rec in records:
  tu,src,dst,z,c=rec;pa=ref_pos(src,tu);pb=ref_pos(dst,tu);dv=pb-pa;d=max(np.linalg.norm(dv),1e-6);u=dv/d
  innovation=d+float(c[0])+float(u@np.asarray(c[1:]))-z
  (gated if abs(innovation)<=args.range_gate else gate_reject).append((rec,innovation))
 records=[q[0] for q in gated]
 print('range gate',args.range_gate,'m kept',len(records),'rejected',len(gate_reject),'pairs',{str(k):sum(1 for r in records if r[1:3]==k) for k in cal})
 def selected(mode,src,dst):
  if mode=='imu':return False
  if mode=='direct':return src==156 or dst==156
  if mode=='156_to_153':return src==156 and dst==153
  if mode=='153_to_156':return src==153 and dst==156
  if mode=='156_to_154':return src==156 and dst==154
  if mode=='154_to_156':return src==154 and dst==156
  if mode=='156_out':return src==156 and dst in (153,154)
  if mode=='156_in':return dst==156 and src in (153,154)
  if mode=='peers':return src in (153,154) and dst in (153,154)
  if mode=='no_static':return dst!=155
  if mode=='anchor':return (src,dst) in ((153,154),(154,153),(154,155))
  if mode=='step':return (src,dst) in ((153,154),(154,153),(154,155),(156,154),(154,156))
  if mode=='full':return True
  raise ValueError(f'Unknown mode: {mode}')
 def run(mode):
  graph=gtsam.NonlinearFactorGraph()
  for j in range(base.size()):graph.add(base.at(j))
  used=0
  for tu,src,dst,z,c in records:
   if not selected(mode,src,dst):continue
   w1=get_weights(tu,t0,args.dt,N);wa=[];wb=[]
   if src==156:wa=[(posekey(i),w) for i,w in w1]
   else:wa=[(nodekey(src,i),w) for i,w in w1]
   if dst==155:wb=[]
   elif dst==156:wb=[(posekey(i),w) for i,w in get_weights(tu,t0,args.dt,N)]
   else:wb=[(nodekey(dst,i),w) for i,w in get_weights(tu,t0,args.dt,N)]
   # Factor generalized for Pose3/Point3 endpoint variables.
   keys=list(dict.fromkeys([k for k,w in wa+wb]));dp=np.asarray(c[1:]);c0=float(c[0])
   def rf(this,vals,jacs,_wa=wa,_wb=wb,_z=z,_dp=dp,_c=c0,_dst=dst):
    coeff={};pa=np.zeros(3);pb=static.copy() if _dst==155 else np.zeros(3)
    def pos(k):return np.asarray(vals.atPose3(k).translation()) if k in POSE_KEYS else np.asarray(vals.atPoint3(k))
    for k,w in _wa:pa+=w*pos(k);coeff.setdefault(k,[0.,0.])[0]+=w
    for k,w in _wb:pb+=w*pos(k);coeff.setdefault(k,[0.,0.])[1]+=w
    dv=pb-pa;d=max(np.linalg.norm(dv),1e-6);u=dv/d;J=-u-(_dp-u*(u@_dp))/d
    if jacs is not None:
     for j,k in enumerate(this.keys()):
      aa,bb=coeff.get(k,(0.,0.));g=((aa-bb)*J).reshape(1,3)
      if k in POSE_KEYS:q=np.zeros((1,6));q[0,3:6]=g[0]@np.asarray(vals.atPose3(k).rotation().matrix());jacs[j]=q
      else:jacs[j]=g
    return np.array([d+_c+u@_dp-_z])
   nm=gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Huber(args.huber_k),gtsam.noiseModel.Isotropic.Sigma(1,args.range_sigma))
   graph.add(gtsam.CustomFactor(nm,keys,rf));used+=1
  # Give every ablation an independent Values copy. Some GTSAM bindings expose
  # optimizer state through the supplied Values object, which would otherwise
  # make results depend on the order variants are run.
  seed=gtsam.Values()
  for i in range(N):
   seed.insert(posekey(i),init.atPose3(posekey(i)))
   seed.insert(velkey(i),init.atVector(velkey(i)))
   for n in (153,154):seed.insert(nodekey(n,i),init.atPoint3(nodekey(n,i)))
  seed.insert(B,init.atConstantBias(B))
  initial_cost=graph.error(seed)
  result=gtsam.LevenbergMarquardtOptimizer(graph,seed).optimize()
  xyz=np.array([np.asarray(result.atPose3(posekey(i)).translation()) for i in range(N)])
  agent={}
  for n in (153,154):agent[n]=np.array([np.asarray(result.atPoint3(nodekey(n,i))) for i in range(N)])
  agent[156]=xyz
  residuals={}
  for tu,src,dst,z,c in records:
   if not selected(mode,src,dst):continue
   wa=get_weights(tu,t0,args.dt,N);pa=sum((w*agent[src][i] for i,w in wa),np.zeros(3))
   if dst==155:pb=static
   else:pb=sum((w*agent[dst][i] for i,w in wa),np.zeros(3))
   dv=pb-pa;d=max(np.linalg.norm(dv),1e-6);u=dv/d;r=d+float(c[0])+float(u@np.asarray(c[1:]))-z
   residuals.setdefault((src,dst),[]).append(r)
  return xyz,used,graph.error(result),initial_cost,residuals
 # Truth only for scoring, never inserted into the graph.
 truth_xyz=enu(tb);truth=interp(times,nt,truth_xyz)
 def score(x):
  e=x-truth;return np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1))),np.sqrt(np.mean(np.sum(e**2,axis=1))),np.percentile(np.linalg.norm(e[:,:2],axis=1),95)
 modes=tuple(args.modes.split(','))
 variants={m:run(m) for m in modes}
 print('P0 seed H/3D/P95',score(seed_xyz))
 for m,(x,n,c,ci,_) in variants.items():print(m,'H/3D/P95',score(x),'range factors',n,'cost',ci,'->',c)
 np.savetxt(out/'variants.csv',np.column_stack([times-nt[0],truth,seed_xyz]+[variants[m][0] for m in modes]),delimiter=',',header='t,truth_e,truth_n,truth_u,seed_e,seed_n,seed_u,'+','.join(f'{m}_{v}' for m in modes for v in ('e','n','u')),comments='')
 for mode,(_,_,_,_,res) in variants.items():
  with open(out/f'range_residuals_{mode}.csv','w') as f:
   f.write('src,dst,n,mean_m,median_m,rmse_m,p95_abs_m,frac_abs_gt_3m,max_abs_m\n')
   for (src,dst),rr in sorted(res.items()):
    rr=np.asarray(rr);f.write(f'{src},{dst},{len(rr)},{rr.mean():.5f},{np.median(rr):.5f},{np.sqrt(np.mean(rr**2)):.5f},{np.percentile(np.abs(rr),95):.5f},{np.mean(np.abs(rr)>3):.5f},{np.max(np.abs(rr)):.5f}\n')
 with open(out/'summary.txt','w') as f:
  f.write(f'window {args.start}-{args.start+args.duration} s; 156 GNSS factors before P0 elapsed t={args.gnss_cut}s only (count={gnss_count}); gate={args.range_gate}m; rejected={len(gate_reject)}\n')
  f.write(f'P0 seed H/3D/P95={score(seed_xyz)}\n')
  for m,(x,n,c,ci,_) in variants.items():f.write(f'{m}: H/3D/P95={score(x)}, factors={n}, graph_cost={ci}->{c}\n')

if __name__=='__main__':main()
