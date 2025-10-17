import threading
import time
import socket
import Lib.EGM.egm_pb2 as egm_pb2
import csv
import numpy as np
import typing as tp
from Lib.Transformation.Core import Homogeneous_Transformation_Matrix_Cls as HTM_Cls
import Lib.Transformation.Utilities.Mathematics as Mathematics

CONST_BUFSIZE = 2**16
last_read_time = 0
last_write_time = 0
time_between_writes = 0

class EGM_Control_Cls(object):
    def __init__(self, id_address: str = '127.0.0.1', port_number: int = 6511):
        self.csv_file = open('Datos.csv', 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['Read Timestamp (s)', 'Joint_1_read', 'Joint_2_read', 'Joint_3_read', 'Joint_4_read', 'Joint_5_read'])
        self.csv_datos_row = []
        self.enable_external_joint = False  # You need to define and set this variable appropriately
        try:
            self.__udp_client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.__udp_client.bind((id_address, port_number))
        except socket.error as e:
            print(f'[ERROR] Information: {e}')
            print('[ERROR] An error occurred while creating the socket. The IP address or port was incorrectly entered.')

        self.__sensor_message_r = egm_pb2.EgmRobot()
        self.__t = 0.0
        self.__T_EE = HTM_Cls(None, np.float64)
        self.__theta = []

    @property
    def Time(self) -> float:
        return self.__t

    @property
    def Theta(self) -> tp.List[float]:
        return Mathematics.Degree_To_Radian(self.__theta)

    @property
    def T_EE(self) -> tp.List[tp.List[float]]:
        return self.__T_EE

    def Close(self) -> None:
        self.__udp_client.close()

    def receive_data(self):
        global last_read_time
        while True:
            try:
                (data, end_point) = self.__udp_client.recvfrom(CONST_BUFSIZE)
                current_time = time.perf_counter()
                time_between_calls = current_time - last_read_time
                last_read_time = current_time
                theta_grados = Mathematics.Radian_To_Degree(self.__theta)

                # Escribir el tiempo en el archivo CSV
                self.csv_datos_row.extend([current_time])
                #print(self.__theta)
                self.csv_datos_row.extend([self.__theta])
                self.csv_writer.writerow(self.csv_datos_row)
                self.csv_datos_row = []

                if data is not None:
                    self.__sensor_message_r.ParseFromString(data)
                    self.__t = self.__sensor_message_r.header.tm

                    p = np.array([self.__sensor_message_r.feedBack.cartesian.pos.x,
                                  self.__sensor_message_r.feedBack.cartesian.pos.y,
                                  self.__sensor_message_r.feedBack.cartesian.pos.z], dtype=np.float64)

                    q = np.array([self.__sensor_message_r.feedBack.cartesian.orient.u0,
                                  self.__sensor_message_r.feedBack.cartesian.orient.u1,
                                  self.__sensor_message_r.feedBack.cartesian.orient.u2,
                                  self.__sensor_message_r.feedBack.cartesian.orient.u3], dtype=np.float64)

                    self.__T_EE = HTM_Cls(None, np.float64).Rotation(q, 'QUATERNION').Translation(p)

                    if self.enable_external_joint:
                        self.__theta = np.append(np.array(self.__sensor_message_r.feedBack.joints.joints, dtype=np.float64),
                                                 np.array(self.__sensor_message_r.feedBack.externalJoints.joints, dtype=np.float64))
                    else:
                        self.__theta = np.array(self.__sensor_message_r.feedBack.joints.joints, dtype=np.float64)

            except socket.error as e:
                print(f'[ERROR] Information: {e}')
                print('[ERROR] An error occurred while receiving the socket.')


