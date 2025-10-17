#!/usr/bin/env python3
"""
Nodo ROS2 para generar una trayectoria en forma de onda seno y publicarla en dos tópicos:
  - 'send_trajectory' (para el robot 1)
  - 'send_trajectory_robot2' (para el robot 2)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np

class SineTrajectoryNode(Node):
    def __init__(self):
        # Inicializa el nodo con el nombre "sine_trajectory_node"
        super().__init__('sine_trajectory_node')
        
        # Publicador para enviar la trayectoria al tópico 'send_trajectory'
        self.publisher = self.create_publisher(JointState, 'send_trajectory', 10)
        # Publicador adicional para enviar la trayectoria al tópico 'send_trajectory_robot2'
        self.publisher_robot2 = self.create_publisher(JointState, 'send_trajectory_robot2', 10)
        
        # Período del timer (en segundos)
        self.timer_period = 0.004  # 4 ms
        
        # Variables para la computación de la trayectoria seno
        self.time_elapsed = 0.0   # Tiempo transcurrido en segundos
        self.amplitude = 3        # Amplitud de la onda seno
        self.frequency = 0.2      # Frecuencia en Hz
        self.phase = 0.0          # Fase de la onda seno

        # Crea un timer que llama al método publish_trajectory cada timer_period segundos
        self.timer = self.create_timer(self.timer_period, self.publish_trajectory)
        self.get_logger().info('Sine trajectory node started.')

    def publish_trajectory(self):
        """
        Calcula la trayectoria de la primera articulación mediante una función seno y publica
        un mensaje JointState con ese valor para la primera articulación y 0 para el resto.
        El mensaje se publica en los tópicos 'send_trajectory' y 'send_trajectory_robot2'.
        """
        # Cálculo de la primera articulación usando la función seno
        joint_angle_1 = self.amplitude * np.sin(2 * np.pi * self.frequency * self.time_elapsed + self.phase)
        
        # Crear el mensaje JointState y rellenar sus campos
        joint_state_msg = JointState()
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        # Se asume que el robot tiene 6 articulaciones
        joint_state_msg.name = [f'joint_{i+1}' for i in range(6)]
        joint_state_msg.position = [joint_angle_1, 0.0, 0.0, 0.0, 90.0, 0.0]

        # Publicar el mensaje en ambos tópicos
        self.publisher.publish(joint_state_msg)
        self.publisher_robot2.publish(joint_state_msg)
        
        # Incrementar el tiempo transcurrido
        self.time_elapsed += self.timer_period

def main(args=None):
    # Inicializa la librería cliente de ROS2
    rclpy.init(args=args)
    node = SineTrajectoryNode()
    try:
        # Spin del nodo para ejecutar sus callbacks
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node stopped by user.")
    finally:
        # Cierre del nodo de forma segura
        rclpy.shutdown()

if __name__ == '__main__':
    main()
