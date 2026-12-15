"""Record measured APF vector and target; infer net repulsion only before clipping."""
import json
import sys
import numpy as np
from geometry import ROOT
import scenarios
import rclpy
from navigation import Volume, Planner


class Probe(scenarios.LocalCostVolumeAPF):
    history=[]
    def publish_velocity(self,vx,vy,vz,frame=None):
        p=self.odom.pose.pose.position
        xyz=np.array([p.x,p.y,p.z])
        target,index,deviation=self.select_path_target(xyz)
        attract=(target-xyz)*self.k_att
        v=np.array([vx,vy,vz])
        unsaturated=np.linalg.norm(v)<self.max_speed-1e-6 and abs(vz)<self.max_vertical_speed-1e-6
        self.history.append(dict(position=xyz.tolist(),target=target,index=index,
                            attraction=attract.tolist(),velocity=v.tolist(),
                            net_minus_attraction=(v-attract).tolist() if unsaturated else None))
        super().publish_velocity(vx,vy,vz,frame)


if __name__=='__main__':
    rclpy.init()
    v=Volume(ROOT/'docs/validation/m2/tunnel.bt','/tmp/r1reader')
    planner=Planner(v)
    scenarios.LocalCostVolumeAPF=Probe
    result=scenarios.obstruction(planner)
    (ROOT/'docs/validation/m2r1/forces.json').write_text(json.dumps(Probe.history,indent=2)+'\n')
    planner.node.destroy_node()
    rclpy.shutdown()
