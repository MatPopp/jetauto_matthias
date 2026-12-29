"""Only listens. record_tidying.py recordings/tidying/NAME SECONDS -> run.jsonl [time, name, values], pictures, maps. Ends at 500 MB or with less than 5 GB free."""
import sys,json,time,os,math,signal,shutil,zlib,base64,cv2,numpy as np,rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy as R,DurabilityPolicy as D
from rclpy.serialization import deserialize_message as unpack
from sensor_msgs.msg import Image,CameraInfo,LaserScan
from rcl_interfaces.msg import Log
from std_msgs.msg import String,UInt16
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry,OccupancyGrid,Path
from tf2_msgs.msg import TFMessage
from servo_controller_msgs.msg import ServoStateList,ServosPosition
O=sys.argv[1]; END=time.time()+float(sys.argv[2]); LIMIT=500e6; os.makedirs(O,exist_ok=True)
rclpy.init(); n=rclpy.create_node('tidy_recorder'); f=open(O+'/run.jsonl','x',encoding='utf8'); used=0; count={}; raw={}; last={}
def r(v,k=4): return [round(float(x),k) for x in v]
def put(name,v):
    global used
    s=json.dumps([round(time.time(),4),name,v],ensure_ascii=False)+'\n'; f.write(s); used+=len(s); count[name]=count.get(name,0)+1
def save(name,b):
    global used
    open(os.path.join(O,name),'wb').write(b); used+=len(b)
def due(name,s):
    if time.time()-last.get(name,0)<s: return False
    last[name]=time.time(); return True
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))
def sub(kind,topic,name,values,rel=R.BEST_EFFORT,depth=50,every=0,dur=D.VOLATILE,has=None):
    # raw + unpack only when wanted: saves processor time
    def cb(b):
        if has and has not in b: return
        if every and not due(name,every): return
        v=values(unpack(b,kind))
        if v is not None: put(name,v)
    n.create_subscription(kind,topic,cb,QoSProfile(depth=depth,reliability=rel,durability=dur),raw=True)
tw=lambda t:r((t.linear.x,t.linear.y,t.angular.z))
def odom(m):
    p=m.pose.pose; return [round(m.header.stamp.sec+m.header.stamp.nanosec*1e-9,3),*r((p.position.x,p.position.y,yaw(p.orientation))),*tw(m.twist.twist)]
def tf(m):
    for t in m.transforms:
        if t.header.frame_id=='map':
            x=t.transform; v=r((x.translation.x,x.translation.y,yaw(x.rotation)))
            if v!=old.get('m'): old['m']=v; return v
def grid(m):
    i=m.info; return [i.width,i.height,round(i.resolution,3),*r((i.origin.position.x,i.origin.position.y),3),base64.b64encode(zlib.compress(np.array(m.data,np.int8).tobytes())).decode()]
def log(m): 
    if m.name=='servo_widget': raw['event']=m.msg
    return [m.level,m.name,m.msg[:4000]]
old={}
def servos(m):
    v={s.id:s.position for s in m.servo_state}
    if v==old.get('s') and time.time()-old['t']<1: return None
    old.update(s=v,t=time.time()); return v
sub(Twist,'/controller/cmd_vel','cmd',tw); sub(Twist,'/nav/cmd_vel','nav_cmd',tw)
sub(Odometry,'/odom','odom',odom,every=.03); sub(TFMessage,'/tf','map_odom',tf,depth=100,has=b'\x04\0\0\0map\0')
sub(ServosPosition,'/servo_controller','servo_cmd',lambda m:[round(m.duration,3),{p.id:round(p.position,1) for p in m.position}],R.RELIABLE)
sub(ServoStateList,'/controller_manager/servo_states','servos',servos)
sub(LaserScan,'/scan','scan',lambda m:[round(m.angle_min,4),round(m.angle_increment,6),[round(v,2) if v==v and v<1e3 else None for v in m.ranges]],every=.5,depth=2)
sub(OccupancyGrid,'/global_costmap/costmap','global_costmap',grid,R.RELIABLE,1,10,D.TRANSIENT_LOCAL); sub(OccupancyGrid,'/map_nav','map_nav',grid,R.RELIABLE,1,10,D.TRANSIENT_LOCAL)
sub(Path,'/plan','plan',lambda m:[r((p.pose.position.x,p.pose.position.y),3) for p in m.poses[::4]],every=.5)
sub(String,'/jetauto_panel/map_objects','map_objects',lambda m:m.data,R.RELIABLE,5,1); sub(String,'/search/state','search_state',lambda m:m.data,R.RELIABLE,1,1,D.TRANSIENT_LOCAL)
sub(UInt16,'/ros_robot_controller/battery','battery',lambda m:m.data,every=5); sub(Log,'/rosout','log',log,R.RELIABLE,200)
for k,t,q in (('rgb','/depth_cam/rgb0/image_raw',Image),('depth','/depth_cam/depth0/image_raw',Image),('info','/depth_cam/rgb0/camera_info',CameraInfo)):
    n.create_subscription(q,t,lambda b,k=k:raw.__setitem__(k,(time.time(),b)),QoSProfile(depth=1,reliability=R.BEST_EFFORT),raw=True)
def rgb():
    m=unpack(raw['rgb'][1],Image); a=np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,3); return a[:,:,::-1] if m.encoding=='rgb8' else a
def film():
    global used
    if 'rgb' in raw and time.time()-raw['rgb'][0]<1:
        name=f'film_{time.time():.2f}.jpg'; save(name,cv2.imencode('.jpg',cv2.resize(rgb(),(320,200)),[1,75])[1].tobytes()); put('film',name)
    if raw.pop('event',None) and 'rgb' in raw and 'depth' in raw and due('event',.7):
        t=f'{time.time():.2f}'; save(f'event_{t}_rgb.jpg',cv2.imencode('.jpg',rgb(),[1,90])[1].tobytes())
        m=unpack(raw['depth'][1],Image); save(f'event_{t}_depth.png',cv2.imencode('.png',np.frombuffer(m.data,np.uint16).reshape(m.height,m.width),[16,1])[1].tobytes()); put('event',t)
cpu=[None]
def load():
    v=[int(x) for x in open('/proc/stat').readline().split()[1:9]]
    if cpu[0]: d=[a-b for a,b in zip(v,cpu[0])]; put('cpu',round(1-(d[3]+d[4])/max(sum(d),1),3))
    cpu[0]=v; f.flush()
    if 'info' in raw and not os.path.exists(O+'/camera_info.json'): save('camera_info.json',json.dumps({'k':list(unpack(raw['info'][1],CameraInfo).k)}).encode())
def tell(): print(time.strftime('%H:%M:%S'),f'{used/1e6:.0f} MB',count,flush=True)
n.create_timer(.4,film); n.create_timer(1.,load); n.create_timer(15.,tell)
stop=[0]
for s in (signal.SIGTERM,signal.SIGINT): signal.signal(s,lambda *_:stop.__setitem__(0,1))
while not stop[0] and time.time()<END and used<LIMIT and (int(time.time())%10 or shutil.disk_usage(O).free>5e9):
    rclpy.spin_once(n,timeout_sec=.2)
f.flush(); tell(); print('ended',flush=True); os._exit(0)
