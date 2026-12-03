import rclpy, json, time
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init(); n=Node("peek"); got=[]
n.create_subscription(String,"/people/poses",lambda m: got.append(json.loads(m.data)),10)
t0=time.time()
while time.time()-t0<30: rclpy.spin_once(n,timeout_sec=0.2)
for g in got[::8]:
    print(round(g["t_sim_s"],1), " ".join("%s:(%.0f,%.0f)"%(p["prim"].split("_")[-1],p["x"],p["y"]) for p in g["pedestres"]))
