"""Plan an ordered mission in camera_init on a versioned M1 map. No motion output."""
import argparse
import json
import sys
from pathlib import Path

import rclpy
from navigation import Mission, Planner, Volume


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bt",type=Path)
    parser.add_argument("--reader",default="/tmp/m2_read_tree")
    parser.add_argument("--start",nargs=3,type=float,required=True,metavar=("X","Y","Z"))
    parser.add_argument("--goal",action="append",nargs=4,type=float,required=True,metavar=("X","Y","Z","YAW_RAD"))
    args=parser.parse_args()
    rclpy.init()
    planner=Planner(Volume(args.bt,args.reader))
    mission=Mission(planner,[(g[:3],g[3]) for g in args.goal])
    position=args.start
    try:
        while mission.state=="READY":
            leg=mission.next_path(position)
            print(json.dumps(leg),flush=True)
            if not leg["feasible"]:
                return 2
            position=leg["path"][-1]
            if not mission.arrived(position,leg["yaw_rad"]):
                return 3
        return 0
    except KeyboardInterrupt:
        mission.cancel()
        return 130
    finally:
        planner.node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    sys.exit(main())
