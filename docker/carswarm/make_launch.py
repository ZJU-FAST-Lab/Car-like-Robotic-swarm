"""Writes a headless launch file for one trial from the unmodified upstream launch files."""
import os
import subprocess

CAR = {"car_width": 2.1, "car_length": 4.80, "car_wheelbase": 3.00, "car_front_suspension": 0.93,
       "car_rear_suspension": 1.10, "car_max_steering_angle": 55.0, "car_d_cr": 1.3864}
MAP = {"map_size_x": 90.0, "map_size_y": 90.0, "map_size_z": 5.0,
       "origin_x": -45.0, "origin_y": -45.0, "origin_z": 0.1, "lidar_height": 0.0}


def find(package):
    return subprocess.check_output(["rospack", "find", package], text=True).strip()


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise RuntimeError("upstream launch file changed: %r" % old)
    return text.replace(old, new)


def write(directory, scene, trial, starts, goals, planner, vmax, rtf):
    """Same nodes and parameters as swarm.launch, without rviz; returns the launch file name."""
    planner_dir = find("traj_planner")
    with open(os.path.join(planner_dir, "launch", "advanced_param.xml")) as f:
        xml = f.read()
    # The speed limit of the search is a constant in the upstream file: set it with that of the optimizer.
    xml = replace_once(xml, 'name="search/max_vel" value="6.0"', 'name="search/max_vel" value="$(arg max_vel)"')
    # One stdout file per car instead of a mixed console.
    xml = replace_once(xml, 'type="planner_node" output="screen"',
                       'type="%s" output="log" launch-prefix="stdbuf -oL"'
                       % ("planner_node" if planner == "full" else "planner_node_ablation"))
    params = os.path.join(directory, "advanced_param.xml")
    with open(params, "w") as f:
        f.write(xml)

    here = os.path.dirname(os.path.abspath(__file__))
    out = ["<launch>",
           '<param name="/use_sim_time" value="true"/>',
           '<param name="/scene/name" value="%s"/>' % scene,
           '<param name="/scene/trial" value="%d"/>' % trial,
           '<param name="/scene/rtf" value="%g"/>' % rtf,
           '<param name="/ablation/topology_guidance" value="%s"/>' % str(planner in ("full", "no_sp", "tg6")).lower(),
           '<param name="/ablation/speed_planning" value="%s"/>' % str(planner in ("full", "no_tg", "tg6")).lower(),
           '<param name="/ablation/guided_nodes" value="%d"/>' % (7 if planner == "tg6" else 20),
           '<include file="$(find swarm_bridge)/launch/bridge.launch">'
           '<arg name="car_id" value="999"/><arg name="broadcast_ip" value="127.0.0.255"/></include>']
    if scene in ("released", "case3r"):
        out.append('<node pkg="map_generator" name="map_generator_easy" type="map_generator_easy.py"/>')
    else:
        out.append('<node pkg="map_generator" name="map_generator_easy" type="map_generator_easy.py" '
                   'launch-prefix="python3 %s/random_map.py"/>' % here)
    for i, (start, goal) in enumerate(zip(starts, goals)):
        out.append('<include file="$(find traj_planner)/launch/simulator.launch"><arg name="car_id" value="%d"/>'
                   '<arg name="init_x" value="%r"/><arg name="init_y" value="%r"/><arg name="init_yaw" value="%r"/>'
                   '</include>' % ((i,) + tuple(start)))
        args = dict(CAR, **MAP)
        args.update(cars_num=len(starts), car_id=i, target_x=goal[0], target_y=goal[1], target_yaw=goal[2],
                    odometry_topic="/car_%d/odometry" % i,
                    lidar_topic="/car_%d_laser_simulator/car_%d_local_pointcloud" % (i, i),
                    map_pub_topic="/car_%d/map" % i, max_vel=float(vmax), max_acc=3.0, max_cur=0.3)
        out.append('<include file="%s">%s</include>' % (
            params, "".join('<arg name="%s" value="%s"/>' % kv for kv in args.items())))
    out.append("</launch>")
    path = os.path.join(directory, "trial.launch")
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")
    return path
