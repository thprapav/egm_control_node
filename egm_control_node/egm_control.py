#!/usr/bin/env python3
import threading
import time
import socket
import xml.etree.ElementTree as ET
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, TwistStamped, WrenchStamped
from std_msgs.msg import Float64MultiArray, MultiArrayDimension

import egm_control_node.utils.EGM.egm_pb2 as egm_pb2
from urdf_parser_py.urdf import URDF
from kdl_parser_py.urdf import treeFromUrdfModel
import PyKDL as kdl


class DualEGMControlNode(Node):
    def __init__(self):
        super().__init__('Dual_egm_control_node')

        # 1) ROS 2 paramenters
        self.declare_parameter('mode', 1)
        self.mode = self.get_parameter('mode').get_parameter_value().integer_value

        self.declare_parameter('ports_config_file', 'config/ports_config.xml')
        ports_config_file = self.get_parameter('ports_config_file').get_parameter_value().string_value

        self.declare_parameter('network_config_file', 'config/network_config.xml')
        network_config_file = self.get_parameter('network_config_file').get_parameter_value().string_value

        # Describe/Define the robot description to recive the complete XML.
        self.declare_parameter('robot_description', '')
        robot_description_param = self.get_parameter('robot_description').get_parameter_value().string_value

        # 2) Read the network config
        tree_net = ET.parse(network_config_file)
        root_net = tree_net.getroot()
        self.host_ip = root_net.find('host_ip').text

        # 3) Read the ports config
        tree_ports = ET.parse(ports_config_file)
        root_ports = tree_ports.getroot()
        # Robot 1 (real y sim)
        self.real1_egm_port          = int(root_ports.find('real/egm_port').text)
        self.real1_joint_vel_port    = int(root_ports.find('real/joint_velocity_port').text)
        self.real1_force_port        = int(root_ports.find('real/force_port').text)

        self.sim1_egm_port           = int(root_ports.find('sim/egm_port').text)
        self.sim1_joint_vel_port     = int(root_ports.find('sim/joint_velocity_port').text)
        self.sim1_force_port         = int(root_ports.find('sim/force_port').text)

        # Robot 2 (real2 y sim2)
        self.real2_egm_port          = int(root_ports.find('real2/egm_port').text)
        self.real2_joint_vel_port    = int(root_ports.find('real2/joint_velocity_port').text)
        self.real2_force_port        = int(root_ports.find('real2/force_port').text)

        self.sim2_egm_port           = int(root_ports.find('sim2/egm_port').text)
        self.sim2_joint_vel_port     = int(root_ports.find('sim2/joint_velocity_port').text)
        self.sim2_force_port         = int(root_ports.find('sim2/force_port').text)

        # 4) Load the urdf
        if robot_description_param.strip() != '':
            robot_model = URDF.from_xml_string(robot_description_param)
        else:
            urdf_path = 'gofa.urdf'
            try:
                robot_model = URDF.from_xml_file(urdf_path)
            except Exception as e:
                self.get_logger().error(f"No se pudo cargar el URDF desde archivo: {urdf_path}\n{e}")
                return

        ok, tree = treeFromUrdfModel(robot_model)
        if not ok:
            self.get_logger().error("No se pudo convertir URDF a KDL")
            return

        self.base_link = 'base_link'
        self.tip_link  = 'tool0'
        self.chain     = tree.getChain(self.base_link, self.tip_link)

        # 5) internal and locks parameters
        
        self.lock = threading.Lock()

        # Robot 1 – states and objectives
        self.real1_target         = [0.0] * 6
        self.sim1_target          = [0.0] * 6
        self.initialized_real1    = False
        self.initialized_sim1     = False
        self.real1_joint_angles   = [0.0] * 6
        self.sim1_joint_angles    = [0.0] * 6
        self.real1_joint_velocities = [0.0] * 6
        self.sim1_joint_velocities  = [0.0] * 6
        self.real1_tcp_pose       = [0.0] * 7  # x, y, z, qx, qy, qz, qw
        self.sim1_tcp_pose        = [0.0] * 7
        self.real1_last_wrench    = None
        self.sim1_last_wrench     = None

        # Timestamps to read latencies – Robot 1
        self.list_ts_send_1   = []
        self.list_ts_recv_1   = []
        self.list_ts_send_sim_1 = []
        self.list_ts_recv_sim_1 = []

        # Robot 2 – states and objectices
        self.real2_target         = [0.0] * 6
        self.sim2_target          = [0.0] * 6
        self.initialized_real2    = False
        self.initialized_sim2     = False
        self.real2_joint_angles   = [0.0] * 6
        self.sim2_joint_angles    = [0.0] * 6
        self.real2_joint_velocities = [0.0] * 6
        self.sim2_joint_velocities  = [0.0] * 6
        self.real2_tcp_pose       = [0.0] * 7
        self.sim2_tcp_pose        = [0.0] * 7
        self.real2_last_wrench    = None
        self.sim2_last_wrench     = None

        # Timestamps to read latencies – Robot 2
        self.list_ts_send_2   = []
        self.list_ts_recv_2   = []
        self.list_ts_send_sim_2 = []
        self.list_ts_recv_sim_2 = []

        # CSV names for Robot 1
        self.csv_send_1   = 'Datos_enviados_joint_states_robot1.csv'
        self.csv_recv_1   = 'Datos_recibidos_joint_states_robot1.csv'
        self.csv_send_sim_1 = 'Datos_enviados_joint_states_sim_robot1.csv'
        self.csv_recv_sim_1 = 'Datos_recibidos_joint_states_sim_robot1.csv'

        # CSV names for Robot 2
        self.csv_send_2   = 'Datos_enviados_joint_states_robot2.csv'
        self.csv_recv_2   = 'Datos_recibidos_joint_states_robot2.csv'
        self.csv_send_sim_2 = 'Datos_enviados_joint_states_sim_robot2.csv'
        self.csv_recv_sim_2 = 'Datos_recibidos_joint_states_sim_robot2.csv'

   
        # 6) Publish ROS 2 – Robot 1
      
        # Robot 1 (real)
        self.pub_real1_js  = self.create_publisher(JointState, 'joint_states_robot1', 10)
        self.pub_real1_jv  = self.create_publisher(JointState, 'joint_velocities_robot1', 10)
        self.pub_real1_mf  = self.create_publisher(WrenchStamped, 'measured_force_robot1', 10)
        self.pub_real1_tp  = self.create_publisher(PoseStamped, 'tcp_pose_robot1', 10)
        self.pub_real1_tv  = self.create_publisher(TwistStamped, 'tcp_velocity_robot1', 10)
        self.pub_real1_jac = self.create_publisher(Float64MultiArray, 'jacobian_robot1', 10)

        # Robot 1 (sim)
        self.pub_sim1_js   = self.create_publisher(JointState, 'joint_states_sim_robot1', 10)
        self.pub_sim1_jv   = self.create_publisher(JointState, 'joint_velocities_sim_robot1', 10)
        self.pub_sim1_mf   = self.create_publisher(WrenchStamped, 'measured_force_sim_robot1', 10)
        self.pub_sim1_tp   = self.create_publisher(PoseStamped, 'tcp_pose_sim_robot1', 10)
        self.pub_sim1_tv   = self.create_publisher(TwistStamped, 'tcp_velocity_sim_robot1', 10)
        self.pub_sim1_jac  = self.create_publisher(Float64MultiArray, 'jacobian_sim_robot1', 10)


        # 7) Publish ROS 2 – Robot 2

        # Robot 2 (real)
        self.pub_real2_js  = self.create_publisher(JointState, 'joint_states_robot2', 10)
        self.pub_real2_jv  = self.create_publisher(JointState, 'joint_velocities_robot2', 10)
        self.pub_real2_mf  = self.create_publisher(WrenchStamped, 'measured_force_robot2', 10)
        self.pub_real2_tp  = self.create_publisher(PoseStamped, 'tcp_pose_robot2', 10)
        self.pub_real2_tv  = self.create_publisher(TwistStamped, 'tcp_velocity_robot2', 10)
        self.pub_real2_jac = self.create_publisher(Float64MultiArray, 'jacobian_robot2', 10)

        # Robot 2 (sim)
        self.pub_sim2_js   = self.create_publisher(JointState, 'joint_states_sim_robot2', 10)
        self.pub_sim2_jv   = self.create_publisher(JointState, 'joint_velocities_sim_robot2', 10)
        self.pub_sim2_mf   = self.create_publisher(WrenchStamped, 'measured_force_sim_robot2', 10)
        self.pub_sim2_tp   = self.create_publisher(PoseStamped, 'tcp_pose_sim_robot2', 10)
        self.pub_sim2_tv   = self.create_publisher(TwistStamped, 'tcp_velocity_sim_robot2', 10)
        self.pub_sim2_jac  = self.create_publisher(Float64MultiArray, 'jacobian_sim_robot2', 10)


        # 8) Susbcriptor of the trayectory

        # Robot 1
        self.trajectory1_sub = self.create_subscription(
            JointState,
            'send_trajectory',
            self.trajectory1_callback,
            10
        )

        # Robot 2
        self.trajectory2_sub = self.create_subscription(
            JointState,
            'send_trajectory_robot2',
            self.trajectory2_callback,
            10
        )


        # 9)  Sockets UDP Configuration

        # ··· Robot 1
        if self.mode == 2:  # Real Robot 1
            # Socket UDP para EGM real del Robot 1
            try:
                self.real1_udp = self.setup_udp(self.host_ip, self.real1_egm_port)
                self.real1_receive_thread = threading.Thread(target=self.receive_real1, daemon=True)
                self.real1_receive_thread.start()
                self.real1_send_thread    = threading.Thread(target=self.send_real1,    daemon=True)
                self.real1_send_thread.start()
                # Sockets auxiliares: joint_velocity y force
                self.real1_jv_thread = threading.Thread(
                    target=self.handle_socket_loop,
                    args=(self.real1_joint_vel_port, self.pub_real1_jv, 1),
                    daemon=True
                )
                self.real1_jv_thread.start()
                self.real1_f_thread  = threading.Thread(
                    target=self.handle_force_socket_loop,
                    args=(self.real1_force_port, self.pub_real1_mf, 1),
                    daemon=True
                )
                self.real1_f_thread.start()
            except Exception as e:
                self.get_logger().error(f"Error al bindear UDP Robot 1 real: {e}")
                self.real1_udp = None

        if self.mode == 1:  # Simulated Robot 1
            # Socket UDP para EGM sim del Robot 1
            try:
                self.sim1_udp = self.setup_udp(self.host_ip, self.sim1_egm_port)
                self.sim1_receive_thread = threading.Thread(target=self.receive_sim1, daemon=True)
                self.sim1_receive_thread.start()
                self.sim1_send_thread    = threading.Thread(target=self.send_sim1,    daemon=True)
                self.sim1_send_thread.start()
                # Sockets auxiliares: joint_velocity y force
                self.sim1_jv_thread = threading.Thread(
                    target=self.handle_socket_loop,
                    args=(self.sim1_joint_vel_port, self.pub_sim1_jv, 2),
                    daemon=True
                )
                self.sim1_jv_thread.start()
                self.sim1_f_thread  = threading.Thread(
                    target=self.handle_force_socket_loop,
                    args=(self.sim1_force_port, self.pub_sim1_mf, 2),
                    daemon=True
                )
                self.sim1_f_thread.start()
            except Exception as e:
                self.get_logger().error(f"Error al bindear UDP Robot 1 sim: {e}")
                self.sim1_udp = None

        # ··· Robot 2
        if self.mode == 2:  # Real Robot 2
            try:
                self.real2_udp = self.setup_udp(self.host_ip, self.real2_egm_port)
                self.real2_receive_thread = threading.Thread(target=self.receive_real2, daemon=True)
                self.real2_receive_thread.start()
                self.real2_send_thread    = threading.Thread(target=self.send_real2,    daemon=True)
                self.real2_send_thread.start()
                # Sockets auxiliares: joint_velocity y force
                self.real2_jv_thread = threading.Thread(
                    target=self.handle_socket_loop,
                    args=(self.real2_joint_vel_port, self.pub_real2_jv, 3),
                    daemon=True
                )
                self.real2_jv_thread.start()
                self.real2_f_thread  = threading.Thread(
                    target=self.handle_force_socket_loop,
                    args=(self.real2_force_port, self.pub_real2_mf, 3),
                    daemon=True
                )
                self.real2_f_thread.start()
            except Exception as e:
                self.get_logger().error(f"Error al bindear UDP Robot 2 real: {e}")
                self.real2_udp = None

        if self.mode == 1:  # Simulated Robot 2
            try:
                self.sim2_udp = self.setup_udp(self.host_ip, self.sim2_egm_port)
                self.sim2_receive_thread = threading.Thread(target=self.receive_sim2, daemon=True)
                self.sim2_receive_thread.start()
                self.sim2_send_thread    = threading.Thread(target=self.send_sim2,    daemon=True)
                self.sim2_send_thread.start()
                # Sockets auxiliares: joint_velocity y force
                self.sim2_jv_thread = threading.Thread(
                    target=self.handle_socket_loop,
                    args=(self.sim2_joint_vel_port, self.pub_sim2_jv, 4),
                    daemon=True
                )
                self.sim2_jv_thread.start()
                self.sim2_f_thread  = threading.Thread(
                    target=self.handle_force_socket_loop,
                    args=(self.sim2_force_port, self.pub_sim2_mf, 4),
                    daemon=True
                )
                self.sim2_f_thread.start()
            except Exception as e:
                self.get_logger().error(f"Error al bindear UDP Robot 2 sim: {e}")
                self.sim2_udp = None


    # Creation of UDP socket

    def setup_udp(self, host, port):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((host, port))
        sock.settimeout(1.0)
        return sock

    
    # Subscribes to send_trajectory 
    
    def trajectory1_callback(self, msg: JointState):
        with self.lock:
            self.sim1_target  = list(msg.position)
            self.real1_target = list(msg.position)

    def trajectory2_callback(self, msg: JointState):
        with self.lock:
            self.sim2_target  = list(msg.position)
            self.real2_target = list(msg.position)

    # ======================================================
    # === ROBOT 1:  EGM REAL ======================
    # ======================================================
    def receive_real1(self):
        while rclpy.ok():
            try:
                data, ep = self.real1_udp.recvfrom(65536)
                self.real1_endpoint = ep
                self.process_received_data_real1(data)
            except socket.timeout:
                continue
            except Exception:
                continue

    def process_received_data_real1(self, data: bytes):
        msg = egm_pb2.EgmRobot()
        msg.ParseFromString(data)
        with self.lock:
            angles = list(msg.feedBack.joints.joints)
            self.real1_joint_angles = angles
            if not self.initialized_real1:
                self.real1_target = angles.copy()
                self.initialized_real1 = True

            if msg.feedBack.HasField('cartesian'):
                c = msg.feedBack.cartesian
                self.real1_tcp_pose = [
                    c.pos.x, c.pos.y, c.pos.z,
                    c.orient.u1, c.orient.u2, c.orient.u3, c.orient.u0
                ]

        self.publish_real1_states()

    def publish_real1_states(self):
        t = self.get_clock().now().to_msg()
        with self.lock:
            angles    = self.real1_joint_angles
            velocities = self.real1_joint_velocities
            tcp_pose  = self.real1_tcp_pose
            wrench    = self.real1_last_wrench

        # --- Joint States Robot 1 ---
        js = JointState()
        js.header.stamp = t
        js.name = [f'joint_{i+1}' for i in range(6)]
        js.position = angles
        self.pub_real1_js.publish(js)

        # --- TCP Pose Robot 1 ---
        ps = PoseStamped()
        ps.header.stamp = t
        ps.header.frame_id = self.base_link
        ps.pose.position.x = tcp_pose[0]
        ps.pose.position.y = tcp_pose[1]
        ps.pose.position.z = tcp_pose[2]
        ps.pose.orientation.x = tcp_pose[3]
        ps.pose.orientation.y = tcp_pose[4]
        ps.pose.orientation.z = tcp_pose[5]
        ps.pose.orientation.w = tcp_pose[6]
        self.pub_real1_tp.publish(ps)

        # --- Jacobiano Robot 1 ---
        jac_kdl, jac_np, jac_flat = calculate_jacobian(self.chain, angles)
        jac_msg = Float64MultiArray()
        jac_msg.layout.dim = [
            MultiArrayDimension(label='row', size=6, stride=6*6),
            MultiArrayDimension(label='col', size=6, stride=6),
        ]
        jac_msg.layout.data_offset = 0
        jac_msg.data = jac_flat
        self.pub_real1_jac.publish(jac_msg)

        # --- TCP Velocidad Robot 1 ---
        twist_vals = jac_np.dot(np.array(velocities))
        tv = TwistStamped()
        tv.header.stamp = t
        tv.header.frame_id = self.base_link
        tv.twist.linear.x  = twist_vals[0]
        tv.twist.linear.y  = twist_vals[1]
        tv.twist.linear.z  = twist_vals[2]
        tv.twist.angular.x = twist_vals[3]
        tv.twist.angular.y = twist_vals[4]
        tv.twist.angular.z = twist_vals[5]
        self.pub_real1_tv.publish(tv)

        # --- Timestamp de recepción (latencia) Robot 1 ---
        ts_recv = time.perf_counter()
        self.list_ts_recv_1.append(ts_recv)

        # --- Publicar fuerza medida Robot 1 (última) ---
        if wrench:
            self.pub_real1_mf.publish(wrench)

    def send_real1(self):
        while rclpy.ok():
            if not hasattr(self, 'real1_endpoint') or not self.initialized_real1:
                time.sleep(0.004)
                continue

            ts_send = time.perf_counter()
            self.list_ts_send_1.append(ts_send)

            cmd = egm_pb2.EgmSensor()
            cmd.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_CORRECTION
            #cmd.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_REQUEST
            for v in self.real1_target:
                cmd.planned.joints.joints.append(v)
            self.real1_udp.sendto(cmd.SerializeToString(), self.real1_endpoint)
            time.sleep(0.004)

    # ======================================================
    # === ROBOT 1:  EGM SIMULED ====================
    # ======================================================
    def receive_sim1(self):
        while rclpy.ok():
            try:
                data, ep = self.sim1_udp.recvfrom(65536)
                self.sim1_endpoint = ep
                self.process_received_data_sim1(data)
            except socket.timeout:
                continue
            except Exception:
                continue

    def process_received_data_sim1(self, data: bytes):
        msg = egm_pb2.EgmRobot()
        msg.ParseFromString(data)
        with self.lock:
            angles = list(msg.feedBack.joints.joints)
            self.sim1_joint_angles = angles
            if not self.initialized_sim1:
                self.sim1_target = angles.copy()
                self.initialized_sim1 = True

            if msg.feedBack.HasField('cartesian'):
                c = msg.feedBack.cartesian
                self.sim1_tcp_pose = [
                    c.pos.x, c.pos.y, c.pos.z,
                    c.orient.u1, c.orient.u2, c.orient.u3, c.orient.u0
                ]

        self.publish_sim1_states()

    def publish_sim1_states(self):
        t = self.get_clock().now().to_msg()
        with self.lock:
            angles    = self.sim1_joint_angles
            velocities = self.sim1_joint_velocities
            tcp_pose  = self.sim1_tcp_pose
            wrench    = self.sim1_last_wrench

        # --- Joint States SIM Robot 1 ---
        js = JointState()
        js.header.stamp = t
        js.name = [f'joint_{i+1}' for i in range(6)]
        js.position = angles
        self.pub_sim1_js.publish(js)

        # --- TCP Pose SIM Robot 1 ---
        ps = PoseStamped()
        ps.header.stamp = t
        ps.header.frame_id = self.base_link
        ps.pose.position.x = tcp_pose[0]
        ps.pose.position.y = tcp_pose[1]
        ps.pose.position.z = tcp_pose[2]
        ps.pose.orientation.x = tcp_pose[3]
        ps.pose.orientation.y = tcp_pose[4]
        ps.pose.orientation.z = tcp_pose[5]
        ps.pose.orientation.w = tcp_pose[6]
        self.pub_sim1_tp.publish(ps)

        # --- Jacobiano SIM Robot 1 ---
        jac_kdl, jac_np, jac_flat = calculate_jacobian(self.chain, angles)
        jac_msg = Float64MultiArray()
        jac_msg.layout.dim = [
            MultiArrayDimension(label='row', size=6, stride=6*6),
            MultiArrayDimension(label='col', size=6, stride=6),
        ]
        jac_msg.layout.data_offset = 0
        jac_msg.data = jac_flat
        self.pub_sim1_jac.publish(jac_msg)

        # --- TCP Velocidad SIM Robot 1 ---
        twist_vals = jac_np.dot(np.array(velocities))
        tv = TwistStamped()
        tv.header.stamp = t
        tv.header.frame_id = self.base_link
        tv.twist.linear.x  = twist_vals[0]
        tv.twist.linear.y  = twist_vals[1]
        tv.twist.linear.z  = twist_vals[2]
        tv.twist.angular.x = twist_vals[3]
        tv.twist.angular.y = twist_vals[4]
        tv.twist.angular.z = twist_vals[5]
        self.pub_sim1_tv.publish(tv)

        # --- Timestamp  SIM Robot 1 ---
        ts_recv = time.perf_counter()
        self.list_ts_recv_sim_1.append(ts_recv)

        # --- PubliSH fORCE  SIM Robot 1  ---
        if wrench:
            self.pub_sim1_mf.publish(wrench)

    def send_sim1(self):
        while rclpy.ok():
            if not hasattr(self, 'sim1_endpoint') or not self.initialized_sim1:
                time.sleep(0.004)
                continue

            ts_send = time.perf_counter()
            self.list_ts_send_sim_1.append(ts_send)

            cmd = egm_pb2.EgmSensor()
            cmd.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_CORRECTION
            #cmd.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_REQUEST
            for v in self.sim1_target:
                cmd.planned.joints.joints.append(v)
            self.sim1_udp.sendto(cmd.SerializeToString(), self.sim1_endpoint)
            time.sleep(0.004)

    # ======================================================
    # === ROBOT 2:  EGM REAL ======================
    # ======================================================
    def receive_real2(self):
        while rclpy.ok():
            try:
                data, ep = self.real2_udp.recvfrom(65536)
                self.real2_endpoint = ep
                self.process_received_data_real2(data)
            except socket.timeout:
                continue
            except Exception:
                continue

    def process_received_data_real2(self, data: bytes):
        msg = egm_pb2.EgmRobot()
        msg.ParseFromString(data)
        with self.lock:
            angles = list(msg.feedBack.joints.joints)
            self.real2_joint_angles = angles
            if not self.initialized_real2:
                self.real2_target = angles.copy()
                self.initialized_real2 = True

            if msg.feedBack.HasField('cartesian'):
                c = msg.feedBack.cartesian
                self.real2_tcp_pose = [
                    c.pos.x, c.pos.y, c.pos.z,
                    c.orient.u1, c.orient.u2, c.orient.u3, c.orient.u0
                ]

        self.publish_real2_states()

    def publish_real2_states(self):
        t = self.get_clock().now().to_msg()
        with self.lock:
            angles    = self.real2_joint_angles
            velocities = self.real2_joint_velocities
            tcp_pose  = self.real2_tcp_pose
            wrench    = self.real2_last_wrench

        # --- Joint States Robot 2 ---
        js = JointState()
        js.header.stamp = t
        js.name = [f'joint_{i+1}' for i in range(6)]
        js.position = angles
        self.pub_real2_js.publish(js)

        # --- TCP Pose Robot 2 ---
        ps = PoseStamped()
        ps.header.stamp = t
        ps.header.frame_id = self.base_link
        ps.pose.position.x = tcp_pose[0]
        ps.pose.position.y = tcp_pose[1]
        ps.pose.position.z = tcp_pose[2]
        ps.pose.orientation.x = tcp_pose[3]
        ps.pose.orientation.y = tcp_pose[4]
        ps.pose.orientation.z = tcp_pose[5]
        ps.pose.orientation.w = tcp_pose[6]
        self.pub_real2_tp.publish(ps)

        # --- Jacobiano Robot 2 ---
        jac_kdl, jac_np, jac_flat = calculate_jacobian(self.chain, angles)
        jac_msg = Float64MultiArray()
        jac_msg.layout.dim = [
            MultiArrayDimension(label='row', size=6, stride=6*6),
            MultiArrayDimension(label='col', size=6, stride=6),
        ]
        jac_msg.layout.data_offset = 0
        jac_msg.data = jac_flat
        self.pub_real2_jac.publish(jac_msg)

        # --- TCP Velocidad Robot 2 ---
        twist_vals = jac_np.dot(np.array(velocities))
        tv = TwistStamped()
        tv.header.stamp = t
        tv.header.frame_id = self.base_link
        tv.twist.linear.x  = twist_vals[0]
        tv.twist.linear.y  = twist_vals[1]
        tv.twist.linear.z  = twist_vals[2]
        tv.twist.angular.x = twist_vals[3]
        tv.twist.angular.y = twist_vals[4]
        tv.twist.angular.z = twist_vals[5]
        self.pub_real2_tv.publish(tv)

        # --- Timestamp de recepción (latencia) Robot 2 ---
        ts_recv = time.perf_counter()
        self.list_ts_recv_2.append(ts_recv)

        # --- Publicar fuerza medida Robot 2 (última) ---
        if wrench:
            self.pub_real2_mf.publish(wrench)

    def send_real2(self):
        while rclpy.ok():
            if not hasattr(self, 'real2_endpoint') or not self.initialized_real2:
                time.sleep(0.004)
                continue

            ts_send = time.perf_counter()
            self.list_ts_send_2.append(ts_send)

            cmd = egm_pb2.EgmSensor()
            cmd.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_CORRECTION
            #cmd.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_REQUEST
            for v in self.real2_target:
                cmd.planned.joints.joints.append(v)
            self.real2_udp.sendto(cmd.SerializeToString(), self.real2_endpoint)
            time.sleep(0.004)

    # ======================================================
    # === ROBOT 2:  EGM SIMULED ====================
    # ======================================================
    def receive_sim2(self):
        while rclpy.ok():
            try:
                data, ep = self.sim2_udp.recvfrom(65536)
                self.sim2_endpoint = ep
                self.process_received_data_sim2(data)
            except socket.timeout:
                continue
            except Exception:
                continue

    def process_received_data_sim2(self, data: bytes):
        msg = egm_pb2.EgmRobot()
        msg.ParseFromString(data)
        with self.lock:
            angles = list(msg.feedBack.joints.joints)
            self.sim2_joint_angles = angles
            if not self.initialized_sim2:
                self.sim2_target = angles.copy()
                self.initialized_sim2 = True

            if msg.feedBack.HasField('cartesian'):
                c = msg.feedBack.cartesian
                self.sim2_tcp_pose = [
                    c.pos.x, c.pos.y, c.pos.z,
                    c.orient.u1, c.orient.u2, c.orient.u3, c.orient.u0
                ]

        self.publish_sim2_states()

    def publish_sim2_states(self):
        t = self.get_clock().now().to_msg()
        with self.lock:
            angles    = self.sim2_joint_angles
            velocities = self.sim2_joint_velocities
            tcp_pose  = self.sim2_tcp_pose
            wrench    = self.sim2_last_wrench

        # --- Joint States SIM Robot 2 ---
        js = JointState()
        js.header.stamp = t
        js.name = [f'joint_{i+1}' for i in range(6)]
        js.position = angles
        self.pub_sim2_js.publish(js)

        # --- TCP Pose SIM Robot 2 ---
        ps = PoseStamped()
        ps.header.stamp = t
        ps.header.frame_id = self.base_link
        ps.pose.position.x = tcp_pose[0]
        ps.pose.position.y = tcp_pose[1]
        ps.pose.position.z = tcp_pose[2]
        ps.pose.orientation.x = tcp_pose[3]
        ps.pose.orientation.y = tcp_pose[4]
        ps.pose.orientation.z = tcp_pose[5]
        ps.pose.orientation.w = tcp_pose[6]
        self.pub_sim2_tp.publish(ps)

        # --- Jacobiano SIM Robot 2 ---
        jac_kdl, jac_np, jac_flat = calculate_jacobian(self.chain, angles)
        jac_msg = Float64MultiArray()
        jac_msg.layout.dim = [
            MultiArrayDimension(label='row', size=6, stride=6*6),
            MultiArrayDimension(label='col', size=6, stride=6),
        ]
        jac_msg.layout.data_offset = 0
        jac_msg.data = jac_flat
        self.pub_sim2_jac.publish(jac_msg)

        # --- TCP Velocidad SIM Robot 2 ---
        twist_vals = jac_np.dot(np.array(velocities))
        tv = TwistStamped()
        tv.header.stamp = t
        tv.header.frame_id = self.base_link
        tv.twist.linear.x  = twist_vals[0]
        tv.twist.linear.y  = twist_vals[1]
        tv.twist.linear.z  = twist_vals[2]
        tv.twist.angular.x = twist_vals[3]
        tv.twist.angular.y = twist_vals[4]
        tv.twist.angular.z = twist_vals[5]
        self.pub_sim2_tv.publish(tv)

        # --- Timestamp de recepción (latencia) SIM Robot 2 ---
        ts_recv = time.perf_counter()
        self.list_ts_recv_sim_2.append(ts_recv)

        # --- Publicar fuerza medida SIM Robot 2 (última) ---
        if wrench:
            self.pub_sim2_mf.publish(wrench)

    def send_sim2(self):
        while rclpy.ok():
            if not hasattr(self, 'sim2_endpoint') or not self.initialized_sim2:
                time.sleep(0.004)
                continue

            ts_send = time.perf_counter()
            self.list_ts_send_sim_2.append(ts_send)

            cmd = egm_pb2.EgmSensor()
            cmd.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_CORRECTION
            #cmd.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_REQUEST
            for v in self.sim2_target:
                cmd.planned.joints.joints.append(v)
            self.sim2_udp.sendto(cmd.SerializeToString(), self.sim2_endpoint)
            time.sleep(0.004)


    def handle_socket_loop(self, port, publisher, mode_id):
        """
        Recibe en UDP datos de joint velocities (6 floats csv) y los publica como JointState.velocity.
        mode_id:
          1 → Robot 1 Real
          2 → Robot 1 Sim
          3 → Robot 2 Real
          4 → Robot 2 Sim
        """
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind((self.host_ip, port))
        s.settimeout(1.0)
        while rclpy.ok():
            try:
                data, _ = s.recvfrom(1024)
                vals = [float(x) for x in data.decode().split(',')]
                if len(vals) != 6:
                    vals = [0.0] * 6
            except Exception:
                vals = [0.0] * 6

            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.velocity = vals

            publisher.publish(js)

            with self.lock:
                if mode_id == 1:
                    self.real1_joint_velocities = vals
                elif mode_id == 2:
                    self.sim1_joint_velocities = vals
                elif mode_id == 3:
                    self.real2_joint_velocities = vals
                elif mode_id == 4:
                    self.sim2_joint_velocities = vals

    def handle_force_socket_loop(self, port, publisher, mode_id):
        """
        Recibe en UDP datos de force/torque (6 floats csv fx,fy,fz,tx,ty,tz) y los publica como WrenchStamped.
        mode_id:
          1 → Robot 1 Real
          2 → Robot 1 Sim
          3 → Robot 2 Real
          4 → Robot 2 Sim
        """
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind((self.host_ip, port))
        s.settimeout(1.0)
        while rclpy.ok():
            try:
                data, _ = s.recvfrom(1024)
                vals = [float(x) for x in data.decode().split(',')]
                if len(vals) != 6:
                    continue
            except Exception:
                continue

            ws = WrenchStamped()
            ws.header.stamp = self.get_clock().now().to_msg()
            ws.wrench.force.x = vals[0]
            ws.wrench.force.y = vals[1]
            ws.wrench.force.z = vals[2]
            ws.wrench.torque.x = vals[3]
            ws.wrench.torque.y = vals[4]
            ws.wrench.torque.z = vals[5]

            publisher.publish(ws)

            with self.lock:
                if mode_id == 1:
                    self.real1_last_wrench = ws
                elif mode_id == 2:
                    self.sim1_last_wrench = ws
                elif mode_id == 3:
                    self.real2_last_wrench = ws
                elif mode_id == 4:
                    self.sim2_last_wrench = ws


    def destroy_node(self):
        # --- Robot 1 Real (modo 2) ---
        if self.mode == 2:
            # CSV enviado
            try:
                with open(self.csv_send_1, 'w') as f:
                    f.write("Write Timestamp (s)\n")
                    for ts in self.list_ts_send_1:
                        f.write(f"{ts}\n")
                with open(self.csv_recv_1, 'w') as f:
                    f.write("Receive Timestamp (s)\n")
                    for ts in self.list_ts_recv_1:
                        f.write(f"{ts}\n")
            except Exception as e:
                self.get_logger().error(f"Error volcando CSV Robot 1 real: {e}")

        # --- Robot 1 Sim (modo 1) ---
        if self.mode == 1:
            try:
                with open(self.csv_send_sim_1, 'w') as f:
                    f.write("Write Timestamp (s)\n")
                    for ts in self.list_ts_send_sim_1:
                        f.write(f"{ts}\n")
                with open(self.csv_recv_sim_1, 'w') as f:
                    f.write("Receive Timestamp (s)\n")
                    for ts in self.list_ts_recv_sim_1:
                        f.write(f"{ts}\n")
            except Exception as e:
                self.get_logger().error(f"Error volcando CSV Robot 1 sim: {e}")

        # --- Robot 2 Real (modo 2) ---
        if self.mode == 2:
            try:
                with open(self.csv_send_2, 'w') as f:
                    f.write("Write Timestamp (s)\n")
                    for ts in self.list_ts_send_2:
                        f.write(f"{ts}\n")
                with open(self.csv_recv_2, 'w') as f:
                    f.write("Receive Timestamp (s)\n")
                    for ts in self.list_ts_recv_2:
                        f.write(f"{ts}\n")
            except Exception as e:
                self.get_logger().error(f"Error volcando CSV Robot 2 real: {e}")

        # --- Robot 2 Sim (modo 1) ---
        if self.mode == 1:
            try:
                with open(self.csv_send_sim_2, 'w') as f:
                    f.write("Write Timestamp (s)\n")
                    for ts in self.list_ts_send_sim_2:
                        f.write(f"{ts}\n")
                with open(self.csv_recv_sim_2, 'w') as f:
                    f.write("Receive Timestamp (s)\n")
                    for ts in self.list_ts_recv_sim_2:
                        f.write(f"{ts}\n")
            except Exception as e:
                self.get_logger().error(f"Error volcando CSV Robot 2 sim: {e}")

        # Cerrar sockets
        if hasattr(self, 'real1_udp') and self.real1_udp:
            self.real1_udp.close()
        if hasattr(self, 'sim1_udp') and self.sim1_udp:
            self.sim1_udp.close()
        if hasattr(self, 'real2_udp') and self.real2_udp:
            self.real2_udp.close()
        if hasattr(self, 'sim2_udp') and self.sim2_udp:
            self.sim2_udp.close()

        super().destroy_node()

def calculate_jacobian(chain: kdl.Chain, joint_positions):
    n = chain.getNrOfJoints()
    jac_solver = kdl.ChainJntToJacSolver(chain)

    q_kdl = kdl.JntArray(n)
    for i, pos in enumerate(joint_positions):
        q_kdl[i] = pos

    jac_kdl = kdl.Jacobian(n)
    jac_solver.JntToJac(q_kdl, jac_kdl)

    jac_np = np.zeros((6, n))
    for i in range(6):
        for j in range(n):
            jac_np[i, j] = jac_kdl[i, j]

    jac_flat = [jac_kdl[i, j] for i in range(6) for j in range(n)]
    return jac_kdl, jac_np, jac_flat

def main(args=None):
    rclpy.init(args=args)
    node = DualEGMControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down EGM control node.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
