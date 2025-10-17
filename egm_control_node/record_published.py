#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import csv
import time
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Float32, Bool

class CSVRecorder(Node):
    def __init__(self):
        super().__init__('csv_recorder')
        self.get_logger().info("Nodo CSV Recorder iniciado.")

        # Diccionarios para almacenar los archivos y escritores CSV
        self.csv_files = {}
        self.csv_writers = {}

        # Definir los tópicos y sus cabeceras para los archivos CSV
        topics = {
            'joint_states': ['Timestamp'] + [f'Joint_{i+1}' for i in range(6)],
            'tcp_pose': ['Timestamp', 'Pos_x', 'Pos_y', 'Pos_z', 'Ori_x', 'Ori_y', 'Ori_z', 'Ori_w'],
            'motor_state': ['Timestamp', 'Estado_motor'],
            'rapid_exec_state': ['Timestamp', 'Estado_rapid'],
            'utilization_rate': ['Timestamp', 'Utilization_rate'],
            'test_signals': ['Timestamp', 'Test_signal'],
            'mci_convergence': ['Timestamp', 'MCI_convergence'],
            'joint_torques': ['Timestamp'] + [f'Joint_torque_{i+1}' for i in range(6)],
            'motor_torques': ['Timestamp'] + [f'Motor_torque_{i+1}' for i in range(6)]
        }

        # Abrir un archivo CSV para cada tópico y escribir la cabecera
        for topic, header in topics.items():
            file = open(f"{topic}.csv", 'w', newline='')
            writer = csv.writer(file)
            writer.writerow(header)
            self.csv_files[topic] = file
            self.csv_writers[topic] = writer

        # Crear suscriptores para cada uno de los tópicos
        self.create_subscription(JointState, 'joint_states', self.joint_states_callback, 10)
        self.create_subscription(PoseStamped, 'tcp_pose', self.tcp_pose_callback, 10)
        self.create_subscription(String, 'motor_state', self.motor_state_callback, 10)
        self.create_subscription(String, 'rapid_exec_state', self.rapid_exec_state_callback, 10)
        self.create_subscription(Float32, 'utilization_rate', self.utilization_rate_callback, 10)
        self.create_subscription(Float32, 'test_signals', self.test_signals_callback, 10)
        self.create_subscription(Bool, 'mci_convergence', self.mci_convergence_callback, 10)
        self.create_subscription(JointState, 'joint_torques', self.joint_torques_callback, 10)
        self.create_subscription(JointState, 'motor_torques', self.motor_torques_callback, 10)

    def joint_states_callback(self, msg: JointState):
        # Utilizamos la marca de tiempo del mensaje
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        row = [timestamp] + list(msg.position)
        self.csv_writers['joint_states'].writerow(row)

    def tcp_pose_callback(self, msg: PoseStamped):
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pos = msg.pose.position
        ori = msg.pose.orientation
        row = [timestamp, pos.x, pos.y, pos.z, ori.x, ori.y, ori.z, ori.w]
        self.csv_writers['tcp_pose'].writerow(row)

    def motor_state_callback(self, msg: String):
        # Para mensajes de tipo String usamos time.time() como marca de tiempo
        timestamp = time.time()
        row = [timestamp, msg.data]
        self.csv_writers['motor_state'].writerow(row)

    def rapid_exec_state_callback(self, msg: String):
        timestamp = time.time()
        row = [timestamp, msg.data]
        self.csv_writers['rapid_exec_state'].writerow(row)

    def utilization_rate_callback(self, msg: Float32):
        timestamp = time.time()
        row = [timestamp, msg.data]
        self.csv_writers['utilization_rate'].writerow(row)

    def test_signals_callback(self, msg: Float32):
        timestamp = time.time()
        row = [timestamp, msg.data]
        self.csv_writers['test_signals'].writerow(row)

    def mci_convergence_callback(self, msg: Bool):
        timestamp = time.time()
        row = [timestamp, msg.data]
        self.csv_writers['mci_convergence'].writerow(row)

    def joint_torques_callback(self, msg: JointState):
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        row = [timestamp] + list(msg.effort)
        self.csv_writers['joint_torques'].writerow(row)

    def motor_torques_callback(self, msg: JointState):
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        row = [timestamp] + list(msg.effort)
        self.csv_writers['motor_torques'].writerow(row)

    def destroy_node(self):
        # Cerrar todos los archivos CSV al terminar
        for file in self.csv_files.values():
            file.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    csv_recorder = CSVRecorder()
    try:
        rclpy.spin(csv_recorder)
    except KeyboardInterrupt:
        csv_recorder.get_logger().info("Interrupción por teclado recibida.")
    finally:
        csv_recorder.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

