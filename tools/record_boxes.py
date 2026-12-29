"""Only listens: data for locating boxes. record_boxes.py recordings/boxes/NAME SECONDS
run.jsonl: [time received, name, values]; every value begins with the stamp of its message where it has one.
Color (jpg 95) + depth (16 bit png, mm) of the same moment: up to 3 pairs/s while moving, else one every 2 s.
Ends at 3 GB or with less than 10 GB free."""
import sys,json,time,os,math,signal,shutil,struct,zlib,base64,cv2,numpy as np,rclpy
from collections import deque
from rclpy.qos import QoSProfile,ReliabilityPolicy as R,DurabilityPolicy as D
from rclpy.serialization import deserialize_message as unpack
from sensor_msgs.msg import Image,CameraInfo,LaserScan
from std_msgs.msg import String
from nav_msgs.msg import Odometry,OccupancyGrid
from tf2_msgs.msg import TFMessage
from servo_controller_msgs.msg import ServoStateList
O=sys.argv[1]; END=time.time()+float(sys.argv[2]); LIMIT=3e9; FREE=10e9
os.makedirs(O,exist_ok=True); f=open(O+'/run.jsonl','x',encoding='utf8')
rclpy.init(); n=rclpy.create_node('box_recorder'); used=0; count={}; last={}; new={}
T=lambda s: round(s.sec+s.nanosec*1e-9,4)
r=lambda v,k=5:[round(float(x),k) for x in v]
def put(name,v):
    global used
    s=json.dumps([round(time.time(),4),name,v],ensure_ascii=False)+'\n'; f.write(s); used+=len(s); count[name]=count.get(name,0)+1
def due(k,s):
    if time.time()-last.get(k,0)<s: return False
    last[k]=time.time(); return True
def sub(kind,topic,fn,rel=R.BEST_EFFORT,depth=50,dur=D.VOLATILE,every=0,raw=False):
    def cb(m):
        if not every or due(topic,every): fn(m)
    n.create_subscription(kind,topic,cb,QoSProfile(depth=depth,reliability=rel,durability=dur),raw=raw)
def scan(name): return lambda m: put(name,[T(m.header.stamp),m.header.frame_id,round(m.angle_min,6),round(m.angle_increment,7),round(m.time_increment,8),[round(x,3) if math.isfinite(x) else None for x in m.ranges],[round(x) if math.isfinite(x) else None for x in m.intensities]])
pose=[None]
def odom(m):
    p,q,t=m.pose.pose.position,m.pose.pose.orientation,m.twist.twist; pose[0]=(p.x,p.y,2*math.atan2(q.z,q.w))
    put('odom',[T(m.header.stamp),*r(pose[0]),*r((t.linear.x,t.linear.y,t.angular.z),4)])
def tf(name,every):
    def cb(m):
        for t in m.transforms:
            if every and not due((name,t.child_frame_id),every): continue
            p,q=t.transform.translation,t.transform.rotation
            put(name,[T(t.header.stamp),t.header.frame_id,t.child_frame_id,*r((p.x,p.y,p.z,q.x,q.y,q.z,q.w),6)])
    return cb
def grid(m):
    i=m.info; put('map',[T(m.header.stamp),i.width,i.height,round(i.resolution,4),*r((i.origin.position.x,i.origin.position.y),4),base64.b64encode(zlib.compress(np.array(m.data,np.int8).tobytes())).decode()])
def info(name):
    def cb(m):
        if name not in new: new[name]=1; json.dump({'frame':m.header.frame_id,'w':m.width,'h':m.height,'k':list(m.k),'d':list(m.d),'p':list(m.p)},open(f'{O}/{name}.json','w'))
    return cb
sub(LaserScan,'/scan',scan('scan')); sub(LaserScan,'/scan_raw',scan('scan_raw')); sub(Odometry,'/odom',odom)
sub(TFMessage,'/tf',tf('tf',.03),depth=200); sub(TFMessage,'/tf_static',tf('tf_static',0),R.RELIABLE,100,D.TRANSIENT_LOCAL)
sub(ServoStateList,'/controller_manager/servo_states',lambda m:put('servos',{s.id:s.position for s in m.servo_state}))
sub(OccupancyGrid,'/map',grid,R.RELIABLE,1,D.TRANSIENT_LOCAL,5); sub(String,'/jetauto_panel/map_objects',lambda m:put('map_objects',m.data),R.RELIABLE,5,every=1)
sub(String,'/search/state',lambda m:put('search_state',m.data),R.RELIABLE,1,D.TRANSIENT_LOCAL,1)
sub(CameraInfo,'/depth_cam/rgb0/camera_info',info('rgb_info'),every=1); sub(CameraInfo,'/depth_cam/depth0/camera_info',info('depth_info'),every=1)
# images stay packed until they are wanted; the stamp is in bytes 4 - 12
got={'rgb':deque(maxlen=6),'depth':deque(maxlen=6)}; shot=[0,None]
def image(k): return lambda b: got[k].append((struct.unpack_from('<iI',b,4),b))
for k,t in (('rgb','/depth_cam/rgb0/image_raw'),('depth','/depth_cam/depth0/image_raw')): sub(Image,t,image(k),depth=2,raw=True)
def pair():
    global used
    now=time.time(); p,q=pose[0],shot[1]
    moved=p and (not q or math.hypot(p[0]-q[0],p[1]-q[1])>.01 or abs(math.remainder(p[2]-q[2],2*math.pi))>.015)
    if now-shot[0]<(.33 if moved else 2): return
    s=lambda x:x[0]+x[1]*1e-9
    best=min(((abs(s(a[0])-s(b[0])),-s(b[0]),a,b) for a in got['rgb'] for b in got['depth']),key=lambda x:(x[0]>.03,x[1]),default=None)
    if not best or best[0]>.03 or now+best[1]>1: return
    shot[:]=[now,p]; a,b=unpack(best[2][1],Image),unpack(best[3][1],Image); t=f'{T(b.header.stamp):.3f}'
    c=np.frombuffer(a.data,np.uint8).reshape(a.height,a.width,3); c=c[:,:,::-1] if a.encoding=='rgb8' else c
    d=np.frombuffer(b.data,np.uint16).reshape(b.height,b.width)
    for name,x,q in ((f'{t}_rgb.jpg',c,[1,95]),(f'{t}_depth.png',d,[16,1])):
        v=cv2.imencode(name[-4:],x,q)[1].tobytes(); open(f'{O}/{name}','wb').write(v); used+=len(v)
    put('pair',[T(b.header.stamp),T(a.header.stamp),t]); got['rgb'].clear(); got['depth'].clear()
def tell(): f.flush(); print(time.strftime('%H:%M:%S'),f'{used/1e6:.0f} MB',count,flush=True)
n.create_timer(.05,pair); n.create_timer(15.,tell); stop=[0]
for s in (signal.SIGTERM,signal.SIGINT): signal.signal(s,lambda *_:stop.__setitem__(0,1))
while not stop[0] and time.time()<END and used<LIMIT:
    rclpy.spin_once(n,timeout_sec=.2)
    if due('disk',5) and shutil.disk_usage(O).free<FREE: print('disk is getting full'); break
tell(); print('ended',flush=True); os._exit(0)
