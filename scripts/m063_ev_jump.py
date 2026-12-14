"""One isolated visual-odometry outlier for an explicitly selected FI3 run."""
import copy
import os
from pathlib import Path
import rclpy
from m05_lio_bridge import SimBridge


class JumpBridge(SimBridge):
    def odom_callback(self,msg):
        marker=Path(os.environ['M063_FI3_DIR'])/'ev_jump'
        if marker.exists():
            msg=copy.deepcopy(msg)
            msg.pose.pose.position.x+=1.2
            before=self.publish_count
            super().odom_callback(msg)
            if self.publish_count>before:
                marker.rename(marker.with_suffix('.sent'))
                print('FI3 published +1.2m camera_init X',msg.header.stamp,flush=True)
            return
        super().odom_callback(msg)


if __name__=='__main__':
    rclpy.init()
    node=JumpBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
