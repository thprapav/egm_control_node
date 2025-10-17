import rclpy
from rclpy.node import Node

# Importar las clases de mensaje necesarias
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64, Float64MultiArray, Int32, Bool

import csv
import time

class CSVLoggerNode(Node):
    def __init__(self):
        super().__init__('csv_logger_node')
        # Lista de tópicos base (sin el sufijo _sim)
        base_topics = [
            'joint_states',
            'tcp_pose',
            'motor_state',
            'rapid_exec_state',
            'utilization_rate',
            'test_signals',
            'mci_convergence',
            'joint_torques',
            'motor_torques',
            'joint_velocities',
        ]
        # Mapear tópicos base a sus tipos de mensaje ROS 2
        base_type_map = {
            'joint_states': JointState,
            'tcp_pose': PoseStamped,
            'motor_state': Int32,
            'rapid_exec_state': Int32,
            'utilization_rate': Float64,
            'test_signals': Float64MultiArray,
            'mci_convergence': Bool,
            'joint_torques': Float64MultiArray,
            'motor_torques': Float64MultiArray,
            'joint_velocities': Float64MultiArray,
        }
        # Diccionarios para archivos y escritores CSV
        self.files = {}
        self.writers = {}
        # Lista para almacenar suscripciones (evitar recolección por GC)
        self.subscriptions = []
        
        # Crear suscripciones para cada tópico y su versión _sim
        for topic in base_topics:
            msg_type = base_type_map[topic]
            # Suscripción al tópico real
            self._create_topic_subscription(topic, msg_type)
            # Suscripción al tópico simulado
            sim_topic = topic + '_sim'
            self._create_topic_subscription(sim_topic, msg_type)
        
        self.get_logger().info(
            f'Nodo CSVLoggerNode inicializado, registrando {len(self.subscriptions)} suscripciones en CSV.'
        )
    
    def _create_topic_subscription(self, topic_name, msg_type):
        """Crea la suscripción a un tópico y prepara su archivo CSV."""
        # Abrir archivo CSV para este tópico
        file_path = f'{topic_name}.csv'
        f = open(file_path, 'w', newline='')
        writer = csv.writer(f)
        # Guardar archivo y escritor en los diccionarios
        self.files[topic_name] = f
        self.writers[topic_name] = writer
        # Definir el callback para escribir cada línea en el CSV
        def callback(msg):
            timestamp = time.time()
            # Convertir el mensaje a texto plano (eliminar saltos de línea para que sea una sola línea)
            content = str(msg).replace('\n', ' ')
            # Escribir timestamp y contenido del mensaje en el CSV
            writer.writerow([timestamp, content])
            # Volcar inmediatamente al archivo
            f.flush()
        # Crear la suscripción al tópico (QoS por defecto con profundidad 10)
        sub = self.create_subscription(msg_type, topic_name, callback, 10)
        # Almacenar la suscripción para evitar que Python la destruya (evita conflictos con rclpy)
        self.subscriptions.append(sub)
    
    def destroy_node(self):
        """Se ejecuta al cerrar el nodo: cierra todos los archivos CSV abiertos."""
        for f in self.files.values():
            try:
                f.close()
            except Exception as e:
                self.get_logger().error(f'Error cerrando archivo CSV: {e}')
        # Llamar al método destroy_node de la clase base (limpia las suscripciones, etc.)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CSVLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Permitir salir con Ctrl+C
        pass
    finally:
        # Destruir el nodo y cerrar rclpy correctamente
        node.destroy_node()
        rclpy.shutdown()
