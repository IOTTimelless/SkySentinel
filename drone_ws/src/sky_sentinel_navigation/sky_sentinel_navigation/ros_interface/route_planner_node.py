from pathlib import Path
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from sky_sentinel_msgs.msg import NavigationMapSlice
from sky_sentinel_msgs.srv import PlanRoute
from sky_sentinel_navigation.application.mission_navigator import MissionNavigator
class RoutePlannerNode(Node):
    def __init__(self):
        super().__init__('sky_sentinel_route_planner')
        self.declare_parameter('map_bt_path', '')
        p=str(self.get_parameter('map_bt_path').value).strip()
        if not p or not Path(p).is_file(): raise ValueError('map_bt_path must point to a readable OctoMap .bt snapshot')
        self.navigator = MissionNavigator(Path(p))
        self.service = self.create_service(PlanRoute, '/sky_sentinel/navigation/plan_route', self.plan)
        self.map_pub = self.create_publisher(NavigationMapSlice, '/sky_sentinel/navigation/map_slice', 1)
        height = 1.25
        grid = next(self.navigator.volume.layers(heights=(height,)))
        position = grid.info.origin.position
        position.x, position.y, position.z = self.navigator.cam_to_world((position.x, position.y, height))
        grid.header.frame_id = 'world'
        self.map_slice = NavigationMapSlice(map_version=self.navigator.volume.version_id, grid=grid)
        self.create_timer(1.0, self.publish_map_slice)

    def publish_map_slice(self):
        self.map_slice.grid.header.stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(self.map_slice)
    @staticmethod
    def yaw(q): return math.atan2(2.0*(q.w*q.z+q.x*q.y),1.0-2.0*(q.y*q.y+q.z*q.z))
    def plan(self,req,res):
        res.map_version = self.navigator.volume.version_id
        if req.frame_id != 'world' or (req.map_version and req.map_version != res.map_version):
            res.message = 'unsupported_frame_or_map_version'
            return res
        s, g = req.start.position, req.goal.position
        out = self.navigator.plan_world_route(
            req.goal_id, (s.x, s.y, s.z), (g.x, g.y, g.z),
            self.yaw(req.goal.orientation), simplify_min_dist_m=0.0,
        )
        res.feasible=out.feasible; res.path_revision=out.path_revision; res.message=out.reason; res.map_version=out.map_version; res.min_clearance_m=out.min_clearance_m; res.length_m=out.length_m
        for x,y,z,yaw in out.waypoints_world:
            p=Pose(); p.position.x=x; p.position.y=y; p.position.z=z; p.orientation.z=math.sin(yaw/2.0); p.orientation.w=math.cos(yaw/2.0); res.waypoints.append(p)
        return res
    def destroy_node(self): self.navigator.planner.close(); return super().destroy_node()
def main(args=None):
    rclpy.init(args=args); n=RoutePlannerNode()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
