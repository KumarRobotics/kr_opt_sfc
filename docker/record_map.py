"""Save the cloud published by structure_map (20 x 20 x 3 m, as in sfc.launch) in the format of cover_bench."""
import sys

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2

rospy.init_node("record_map")
msg = rospy.wait_for_message("/structure_map/global_gridmap", PointCloud2, timeout=120)
xyz = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)[:, :12].copy()
with open(sys.argv[1], "wb") as f:
    f.write(np.array([-10, -10, 0, 20, 20, 3], dtype=np.float64).tobytes() + xyz.tobytes())
