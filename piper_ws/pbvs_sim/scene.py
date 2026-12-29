"""Build the eye-in-hand PiPER description and Gazebo target world."""

from pathlib import Path
import os
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation
import xacro

LEGACY_START = [0.25, 0.35, -0.45, 0.20, 0.15, -0.20]
# Keep the wrist away from its singularity over the target's Y sweep.
STARTS = {"legacy": LEGACY_START, "tracking": [.25, 1.5, -2.1, .05, .65, -.05],
          "alignment": [.25, 1.3, -1.4, .05, .6, -.05]}
Q_START = STARTS[os.environ.get("PBVS_START", "tracking")]
POINTS = np.array([[-.057, -.040, 0], [.057, -.040, 0],
                   [.057, .040, 0], [-.057, .040, 0]])
COLORS = np.array([[245, 44, 42], [60, 227, 66], [58, 106, 255], [247, 214, 32]])
OPTICAL_ROTATION = Rotation.from_euler("xyz", [-np.pi / 2, 0, -np.pi / 2])
DISTANCE = .29
TCP_OFFSET = np.array([0., 0., .1358])
TCP_STANDOFF = .29
# Panel geometry: elbow Jacobian changes sign near J3 = -2.831 rad.
# Reserve extra travel for tracking lag between the IK preview and servo.
PANEL_J3_MIN = -2.76
PANEL_J3_GOAL_MIN = PANEL_J3_MIN + .20


def pose_chain(root, angles):
    position = np.zeros(3)
    orientation = Rotation.identity()
    for i, angle in enumerate(angles, 1):
        joint = root.find(f"joint[@name='joint{i}']")
        origin = joint.find("origin")
        position += orientation.apply(np.fromstring(origin.get("xyz"), sep=" "))
        orientation *= Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" "))
        orientation *= Rotation.from_rotvec(np.fromstring(joint.find("axis").get("xyz"), sep=" ") * angle)
    return position, orientation


def numbers(values):
    return " ".join(f"{v:.12g}" for v in values)


def visual(name, position, size, color):
    return f"""<visual name="{name}"><pose>{numbers(position)} 0 0 0</pose>
      <geometry><box><size>{numbers(size)}</size></box></geometry>
      <material><ambient>{numbers(color)} 1</ambient><diffuse>{numbers(color)} 1</diffuse>
      <emissive>{numbers(color * .7)} 1</emissive></material></visual>"""


def add_camera_housing(root, mesh):
    # Nominal mechanical layout in link6, independent of the measured RGB ray.
    # DAE origin is the front face. Local mesh X spans the gripper opening (Y).
    wrist = root.find("link[@name='link6']")
    wrist.append(ET.fromstring(f"""<visual name="d435_official_mesh">
      <origin xyz="-0.059 0 0.067" rpy="0 0 1.570796326795"/>
      <geometry><mesh filename="{mesh}"/></geometry></visual>"""))
    # Photo-based L bracket and fasteners, in mm. Visual only.
    def part(name, xyz, geometry, color=".09 .10 .12"):
        position = numbers(np.array(xyz) / 1000)
        wrist.append(ET.fromstring(f"""<visual name="{name}">
          <origin xyz="{position}"/><geometry>{geometry}</geometry>
          <material name="{name}_finish"><color rgba="{color} 1"/></material>
          </visual>"""))

    part("d435_backplate", [-59, 0, 40], '<box size=".026 .086 .004"/>')
    part("d435_arm", [-36, 0, 40], '<box size=".020 .026 .004"/>')
    part("d435_shelf", [-44.5, 0, 51], '<box size=".004 .026 .026"/>')
    for side in (-1, 1):
        part(f"d435_bolt_{side}", [-59, side * 32, 37],
             '<cylinder radius=".003" length=".002"/>', ".65 .67 .70")


def robot_xacro():
    share = Path(get_package_share_directory("piper_description"))
    return share / "urdf/piper_description_gazebo.xacro"


def generate(directory):
    sensor_type = "camera" if os.getenv("PBVS_PANEL") == "1" else "depth"
    width, height = {"320": (320, 240), "640": (640, 480)}[os.getenv("PBVS_WIDTH", "640")]
    root = ET.fromstring(xacro.process_file(str(robot_xacro())).toxml())
    origin, orientation = pose_chain(root, Q_START)
    from piper_pbvs_ctrl.handeye_loader import load_flange_from_camera

    # The loader already returns link6 <- colour optical. Gazebo looks along +X.
    calib = Path(__file__).with_name("sim_mount.calib")
    optical, _ = load_flange_from_camera(str(calib))
    mount_local = optical[:3, 3]
    relative = Rotation.from_matrix(optical[:3, :3])
    mount_rotation = relative * OPTICAL_ROTATION.inv()
    camera_rotation = orientation * relative
    mount_xyz = numbers(mount_local)
    mount_rpy = numbers(mount_rotation.as_euler("xyz"))
    optical_rpy = numbers(OPTICAL_ROTATION.as_euler("xyz"))
    mesh = (directory / "assets/realsense2_description/meshes/d435.dae").resolve().as_uri()
    add_camera_housing(root, mesh)
    for xml in [
        '<link name="piper_tcp"/>',
        f'<joint name="piper_tcp_fixed" type="fixed"><parent link="link6"/><child link="piper_tcp"/><origin xyz="{numbers(TCP_OFFSET)}" rpy="0 0 0"/></joint>', 
        '<link name="pbvs_camera_link"/>',
        '<link name="pbvs_camera_optical_frame"/>',
        f"""<joint name="pbvs_camera_mount" type="fixed"><parent link="link6"/>
        <child link="pbvs_camera_link"/><origin xyz="{mount_xyz}" rpy="{mount_rpy}"/></joint>""",
        f"""<joint name="pbvs_camera_optical" type="fixed"><parent link="pbvs_camera_link"/>
        <child link="pbvs_camera_optical_frame"/><origin xyz="0 0 0" rpy="{optical_rpy}"/></joint>""",
        f"""<gazebo reference="pbvs_camera_link"><sensor name="pbvs_rgbd" type="{sensor_type}">
        <always_on>true</always_on><update_rate>30</update_rate>
        <camera><horizontal_fov>1.16</horizontal_fov><image><width>{width}</width>
        <height>{height}</height><format>R8G8B8</format></image>
        <clip><near>0.03</near><far>4.0</far></clip></camera>
        <plugin name="pbvs_camera" filename="libgazebo_ros_camera.so">
        <ros><namespace>/pbvs</namespace></ros><camera_name>camera</camera_name>
        <frame_name>pbvs_camera_optical_frame</frame_name><min_depth>0.05</min_depth>
        <max_depth>4.0</max_depth></plugin></sensor></gazebo>""",
    ]:
        root.append(ET.fromstring(xml))

    # Set simulation initial positions for repeatable camera visibility on startup.
    for i, value in enumerate(Q_START, 1):
        param = root.find(f"ros2_control/joint[@name='joint{i}']/state_interface[@name='position']/param[@name='initial_value']")
        if param is not None:
            param.text = str(value)
    ET.ElementTree(root).write(directory / "piper_camera.urdf", encoding="unicode")

    board_xyz = origin + orientation.apply(TCP_OFFSET + np.array([0., 0., TCP_STANDOFF]))
    pose = numbers(board_xyz) + " " + numbers(camera_rotation.as_euler("xyz"))
    board = visual("board", [0, 0, .003], [.144, .112, .004], np.array([.12, .14, .17]))
    board += "".join(visual(f"corner{i}", p + [0, 0, .0005], [.020, .020, .001], c / 255)
                     for i, (p, c) in enumerate(zip(POINTS, COLORS)))
    world = f"""<sdf version="1.6"><world name="default">
      <scene><ambient>.6 .6 .6 1</ambient><background>.55 .58 .63 1</background><shadows>false</shadows></scene>
      <physics type="ode"><max_step_size>.002</max_step_size><real_time_update_rate>500</real_time_update_rate></physics>
      <include><uri>model://ground_plane</uri></include>
      <include><uri>model://sun</uri></include>
      <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
        <ros><namespace>/pbvs_truth</namespace></ros><update_rate>30</update_rate></plugin>
      <model name="pbvs_target"><static>true</static><pose>{pose}</pose><link name="board">{board}
        <collision name="board"><pose>0 0 .003 0 0 0</pose>
        <geometry><box><size>.144 .112 .004</size></box></geometry></collision>
      </link></model></world></sdf>"""
    (directory / "target.world").write_text(world)
    np.savez(directory / "scene.npz", q_start=Q_START, board_xyz=board_xyz, board_quat=camera_rotation.as_quat())


if __name__ == "__main__":
    generate(Path(sys.argv[1]))
