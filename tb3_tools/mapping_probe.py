import rclpy,time,math,json
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry,OccupancyGrid
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
rclpy.init();n=rclpy.create_node('detail_mapping_probe');s=[];o=[];maps=[]
n.create_subscription(LaserScan,'/scan',lambda m:s.append(m),qos_profile_sensor_data);n.create_subscription(Odometry,'/odom',lambda m:o.append(m),10);n.create_subscription(OccupancyGrid,'/map',lambda m:maps.append(m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));t=time.monotonic()
while time.monotonic()-t<3:rclpy.spin_once(n,timeout_sec=.1)
result={'counts':[len(s),len(o),len(maps)]}
if s:
 m=s[-1];sectors={}
 for d in range(0,360,30):
  v=[r for i,r in enumerate(m.ranges) if math.isfinite(r) and r>0 and abs(math.atan2(math.sin(m.angle_min+i*m.angle_increment-math.radians(d)),math.cos(m.angle_min+i*m.angle_increment-math.radians(d))))<math.pi/8]
  sectors[d]=round(min(v),3) if v else None
 result['clearance']=sectors
if o:
 p=o[-1].pose.pose;q=p.orientation;result['odom']=[p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
if maps:
 m=maps[-1];result['map']={'width':m.info.width,'height':m.info.height,'known':sum(x>=0 for x in m.data),'free':sum(x==0 for x in m.data),'occupied':sum(x>=65 for x in m.data)}
print(json.dumps(result));n.destroy_node();rclpy.shutdown()
