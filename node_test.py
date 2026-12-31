# watches mapLocalization on the private master and compares it with the reference of the recording
import os,sys,json,collections
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:11999', 'wrong master'
import numpy as np,rospy,tf2_ros
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped
from lidar_localization.msg import LocalizationStatus
rospy.init_node('watch'); d=np.loadtxt(sys.argv[1]); L=[];S=[];P=[]; other=collections.Counter()
pub=rospy.Publisher('/tf',TFMessage,queue_size=100)
def bag(m):   # only odom -> base_link of the recording
    k=[t for t in m.transforms if t.header.frame_id=='odom' and t.child_frame_id=='base_link']
    if k: pub.publish(TFMessage(k))
def tf(m):
    for t in m.transforms:
        if t.child_frame_id=='odom': L.append((rospy.get_time(),t.header.stamp.to_sec(),m._connection_header['callerid']))
buf=tf2_ros.Buffer(rospy.Duration(30)); lis=tf2_ros.TransformListener(buf)
rospy.Subscriber('/tf_bag',TFMessage,bag,queue_size=500); rospy.Subscriber('/tf',TFMessage,tf,queue_size=500)
rospy.Subscriber('/mapLocalization/status',LocalizationStatus,lambda s:S.append((s.header.stamp.to_sec(),s.state_name,s.usable,s.message,s.compute_ms,rospy.get_time())))
rospy.Subscriber('/mapLocalization/pose',PoseWithCovarianceStamped,lambda p:P.append((p.header.stamp.to_sec(),p.pose.pose.position.x,p.pose.pose.position.y)))
import time; t0=time.time()
while time.time()-t0<float(sys.argv[2]) and not rospy.is_shutdown(): time.sleep(0.2)
print('states',collections.Counter((s[1],bool(s[2])) for s in S)); print('messages',collections.Counter(s[3] for s in S if s[3]).most_common(5))
print('first usable after %.1f s'%(next(s[0] for s in S if s[2])-S[0][0]),'| compute ms median %.0f max %.0f'%(np.median([s[4] for s in S]),max(s[4] for s in S)),'| delay scan->status p95 %.2f s'%np.percentile([s[5]-s[0] for s in S if s[2]],95))
print('map->odom from',set(l[2] for l in L),'rate %.0f Hz, longest gap %.3f s, lead median %.2f s'%(len(L)/(L[-1][0]-L[0][0]),max(np.diff([l[0] for l in L])),np.median([l[1]-l[0] for l in L])))
def ref(t):
    i=np.argmin(np.abs(d[:,0]-t)); return d[i,1:3] if abs(d[i,0]-t)<0.02 else None
E=[np.hypot(*(np.array(p[1:])-ref(p[0]))) for p in P if ref(p[0]) is not None]; print('~pose: n %d median %.3f p95 %.3f max %.3f m'%(len(E),np.median(E),np.percentile(E,95),max(E)))
T=[]
for p in P:
    r=ref(p[0])
    try: x=buf.lookup_transform('map','base_link',rospy.Time.from_sec(p[0])).transform.translation
    except Exception: continue
    if r is not None: T.append(np.hypot(x.x-r[0],x.y-r[1]))
print('TF map->base_link: n %d median %.3f p95 %.3f max %.3f m'%(len(T),np.median(T),np.percentile(T,95),max(T)))
