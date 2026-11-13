#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ***************************************************************
# Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
#             Jhoan Simei Sarria (simei@unicauca.edu.co)
# Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
#             Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
# ***************************************************************

import argparse
import csv
import os
import time

import rclpy
from frhal_msgs.srv import ROSCmdInterface
from rclpy.node import Node
from std_msgs.msg import String


class CartesianPointSender(Node):
    def __init__(self, modo: str = "con_pinza"):
        super().__init__('cartesian_point_sender')
        self.modo = modo
        self.con_pinza = (modo == "con_pinza")
        self.client = self.create_client(ROSCmdInterface, '/FR_ROS_API_service')
        self.stop_motion = False  # Bandera para detener la ejecución

        # Espera a que el servicio esté disponible.
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Esperando al servicio /FR_ROS_API_service...')
        self.get_logger().info(f'Servicio conectado. Modo de ejecución: {self.modo.upper()}')

        # Variables para almacenar la posición articular actual y de la pinza.
        self.current_joint_positions = None
        self.current_pinza_positions = None

        # Crear suscripción al tópico que publica la posición articular actual.
        self.subscription = self.create_subscription(
            String,
            '/current_joint_position',
            self.current_joint_callback,
            10
        )

        # Suscripción a la posición real de la pinza (/current_endowrist_position en grados)
        self.pinza_subscription = self.create_subscription(
            String,
            '/current_endowrist_position',
            self.current_pinza_callback,
            10
        )

        # Publicador para enviar comandos a la pinza (/endowrist_command en grados)
        self.pub_pinza_cmd = self.create_publisher(
            String,
            '/endowrist_command',
            10
        )

        # Suscripción al tópico api_command para detener la ejecución si se recibe StopMotion()
        self.api_command_subscriber = self.create_subscription(
            String,
            '/api_command',
            self.api_command_callback,
            10
        )

        # Inicia el envío de comandos.
        self.send_cartesian_points()

    def current_joint_callback(self, msg):
        """Callback para actualizar la posición articular actual (en grados)."""
        try:
            joints = [float(x.strip()) for x in msg.data.split(',')]
            self.current_joint_positions = joints
            self.get_logger().debug(f'Posiciones articulares actuales: {joints}')
        except Exception as e:
            self.get_logger().error(f'Error al parsear las posiciones articulares: {e}')

    def current_pinza_callback(self, msg):
        """Callback para actualizar la posición real de la pinza (en grados: shaft,wrist,jaw_dx,jaw_sx)."""
        try:
            vals = [float(x.strip()) for x in msg.data.split(',')]
            if len(vals) >= 4:
                self.current_pinza_positions = vals[:4]
                self.get_logger().debug(f'Posiciones pinza actuales: {self.current_pinza_positions}')
        except Exception as e:
            self.get_logger().error(f'Error al parsear las posiciones de la pinza: {e}')

    def api_command_callback(self, msg):
        """Callback que escucha el tópico api_command y, si se detecta el comando StopMotion(), activa la bandera de detención."""
        if msg.data.strip() == "StopMotion()":
            self.get_logger().info("Comando StopMotion recibido. Deteniendo ejecución del script...")
            self.stop_motion = True

    def read_cartesian_points(self, file_path):
        """Lee el archivo de posiciones cartesianas y extrae 8 columnas:
        x, y, z, rx, ry, rz, speed y wait (tiempo de espera)."""
        points = []
        try:
            with open(file_path, newline='') as csvfile:
                reader = csv.reader(csvfile, delimiter=',')
                for row in reader:
                    if len(row) < 8:
                        continue  # Se requiere al menos 8 columnas
                    points.append({
                        'x': float(row[0]),
                        'y': float(row[1]),
                        'z': float(row[2]),
                        'rx': float(row[3]),
                        'ry': float(row[4]),
                        'rz': float(row[5]),
                        'speed': float(row[6]),  # Velocidad para MoveL
                        'wait': float(row[7])    # Tiempo de espera (en segundos)
                    })
        except Exception as e:
            self.get_logger().error(f'Error al leer el archivo de puntos cartesianos: {e}')
        return points

    def read_joint_positions(self, file_path):
        """Lee el archivo de posiciones articulares (6 valores en grados por fila)."""
        joint_positions = []
        try:
            with open(file_path, newline='') as csvfile:
                reader = csv.reader(csvfile, delimiter=',')
                for row in reader:
                    if len(row) < 6:
                        continue
                    joints = [float(val) for val in row[:6]]
                    joint_positions.append(joints)
        except Exception as e:
            self.get_logger().error(f'Error al leer el archivo de posiciones articulares: {e}')
        return joint_positions

    def read_endowrist_positions(self, file_path):
        """Lee el archivo endowrist_python_position.txt (4 valores en grados por fila)."""
        pinza_positions = []
        if not os.path.exists(file_path):
            return pinza_positions
        try:
            with open(file_path, newline='') as csvfile:
                reader = csv.reader(csvfile, delimiter=',')
                for row in reader:
                    if len(row) < 4:
                        continue
                    vals = [float(val) for val in row[:4]]
                    pinza_positions.append(vals)
        except Exception as e:
            self.get_logger().error(f'Error al leer el archivo de posiciones de la pinza: {e}')
        return pinza_positions

    def values_close(self, current, desired, tol=1.0):
        """Compara dos listas de posiciones y devuelve True si la diferencia absoluta de cada eje es menor que 'tol'."""
        if current is None or desired is None or len(current) != len(desired):
            return False
        return all(abs(c - d) < tol for c, d in zip(current, desired))

    def wait_until_reached(self, desired_joint, desired_pinza=None, tolerance_robot=1.0, tolerance_pinza=2.0, timeout=60):
        """
        Espera (hasta 'timeout' segundos) hasta que el robot (y la pinza si estamos en modo con_pinza)
        alcancen su posición deseada dentro de las tolerancias.
        """
        if self.con_pinza and desired_pinza is not None:
            self.get_logger().info(
                f'[CON PINZA] Esperando llegada de Robot {desired_joint} y Pinza {desired_pinza}'
            )
        else:
            self.get_logger().info(f'[SIN PINZA] Esperando llegada de Robot {desired_joint}')

        start_time = time.time()
        while True:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.stop_motion:
                self.get_logger().info("Ejecución detenida por comando StopMotion durante la espera.")
                break

            robot_ok = (
                self.current_joint_positions is not None
                and self.values_close(self.current_joint_positions, desired_joint, tolerance_robot)
            )

            if self.con_pinza and desired_pinza is not None:
                pinza_ok = (
                    self.current_pinza_positions is not None
                    and self.values_close(self.current_pinza_positions, desired_pinza, tolerance_pinza)
                )
            else:
                pinza_ok = True

            if robot_ok and pinza_ok:
                if self.con_pinza and desired_pinza is not None:
                    self.get_logger().info("Posición de Robot y Pinza alcanzada.")
                else:
                    self.get_logger().info("Posición articular del Robot alcanzada.")
                break

            if time.time() - start_time > timeout:
                self.get_logger().error("Tiempo de espera excedido sin alcanzar la posición deseada.")
                break
            time.sleep(0.1)

    def send_command(self, command):
        """Envía un comando al servicio y espera la respuesta."""
        req = ROSCmdInterface.Request()
        req.cmd_str = command

        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is not None:
            response = future.result()
            self.get_logger().info(f'Respuesta del servicio: {response.cmd_res}')
        else:
            self.get_logger().error('Error al llamar al servicio.')

    def send_cartesian_points(self):
        base_dir = '/home/miguel/Interfaz Unity AN5'
        cartesian_file = os.path.join(base_dir, 'python_position.txt')
        joint_file = os.path.join(base_dir, 'joint_python_position.txt')
        endowrist_file = os.path.join(base_dir, 'endowrist_python_position.txt')

        points = self.read_cartesian_points(cartesian_file)
        joint_positions = self.read_joint_positions(joint_file)
        pinza_positions = self.read_endowrist_positions(endowrist_file)

        if not points:
            self.get_logger().error('No se encontraron puntos válidos en el archivo de posiciones cartesianas.')
            return
        if len(points) != len(joint_positions):
            self.get_logger().error('El número de puntos cartesianos y posiciones articulares no coincide.')
            return

        # Si el archivo de pinza no tiene la misma cantidad, rellenar con ceros por seguridad
        while len(pinza_positions) < len(points):
            pinza_positions.append([0.0, 0.0, 0.0, 0.0])

        # Separamos en lotes (batch) de 5 puntos
        batch_size = 5
        batches = [points[i:i + batch_size] for i in range(0, len(points), batch_size)]
        joint_batches = [joint_positions[i:i + batch_size] for i in range(0, len(joint_positions), batch_size)]
        pinza_batches = [pinza_positions[i:i + batch_size] for i in range(0, len(pinza_positions), batch_size)]

        for batch_idx, (batch_points, batch_joints, batch_pinza) in enumerate(
            zip(batches, joint_batches, pinza_batches), start=1
        ):
            if self.stop_motion:
                self.get_logger().info("Ejecución detenida por comando StopMotion. Abortando lotes...")
                break

            self.get_logger().info(f'Procesando lote {batch_idx}...')

            # 1. Enviar comandos CARTPoint para almacenar cada punto en el robot (conservando lógica base).
            for i, point in enumerate(batch_points, start=1):
                if self.stop_motion:
                    self.get_logger().info("Ejecución detenida por comando StopMotion. Abortando envío de puntos...")
                    break
                cmd = f"CARTPoint({i},{point['x']},{point['y']},{point['z']},{point['rx']},{point['ry']},{point['rz']})"
                self.send_command(cmd)
                self.get_logger().info(f'Punto almacenado en lote {batch_idx}: {cmd}')

            # 2. Enviar comandos MoveL secuencialmente (y comando de pinza si estamos en modo con_pinza).
            for i, (point, desired_joint, desired_pinza) in enumerate(
                zip(batch_points, batch_joints, batch_pinza), start=1
            ):
                if self.stop_motion:
                    self.get_logger().info("Ejecución detenida por comando StopMotion. Abortando comandos MoveL...")
                    break

                move_cmd = f"MoveL(CART{i},{point['speed']})"
                self.send_command(move_cmd)
                self.get_logger().info(f'Comando enviado en lote {batch_idx}: {move_cmd}')

                if self.con_pinza:
                    msg_pz = String()
                    msg_pz.data = f"{desired_pinza[0]},{desired_pinza[1]},{desired_pinza[2]},{desired_pinza[3]}"
                    self.pub_pinza_cmd.publish(msg_pz)
                    self.get_logger().info(f'Comando pinza publicado en /endowrist_command: {msg_pz.data}')

                # Espera hasta que el robot (y la pinza en modo con_pinza) alcancen la posición deseada.
                self.wait_until_reached(
                    desired_joint,
                    desired_pinza if self.con_pinza else None
                )
                if self.stop_motion:
                    break

                # Espera adicional según lo indicado en la octava columna.
                wait_time = point.get('wait', 0)
                self.get_logger().info(f'Esperando {wait_time} segundos antes de enviar el siguiente comando...')
                time.sleep(wait_time)

            if self.stop_motion:
                break

        if self.stop_motion:
            self.get_logger().info('Trayectoria interrumpida. Cerrando nodo...')
        else:
            self.get_logger().info('Trayectoria completada. Cerrando nodo...')
        self.destroy_node()
        rclpy.shutdown()


def main(args=None):
    parser = argparse.ArgumentParser(description="Ejecutor de trayectorias cartesianas MoveL.")
    parser.add_argument(
        "--modo",
        choices=("con_pinza", "sin_pinza"),
        default="con_pinza",
        help="Modo de operación: 'con_pinza' o 'sin_pinza'",
    )
    parsed_args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    CartesianPointSender(modo=parsed_args.modo)


if __name__ == '__main__':
    main()
