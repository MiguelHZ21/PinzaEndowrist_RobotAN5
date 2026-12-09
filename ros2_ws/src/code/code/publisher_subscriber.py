#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ***************************************************************
# Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
#             Jhoan Simei Sarria (simei@unicauca.edu.co)
# Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
#             Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
# ***************************************************************

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from frhal_msgs.srv import ROSCmdInterface
import http.client
import xmlrpc.client
import socket
import threading
import time

# Comandos de movimiento cuyo rechazo se reporta con el código de error del controlador
MOTION_COMMANDS = ("MoveJ", "MoveL", "MoveC", "SplinePTP", "NewSplinePoint")

ROBOT_IP = "192.168.58.2"

# Periodos del hilo de sondeo (_poll_loop)
PERIODO_TELEMETRIA_S = 0.02      # juntas a 50 Hz
CICLOS_POR_CARTESIANO = 3        # pose TCP 1 de cada 3 ciclos (~17 Hz)
PERIODO_ERROR_S = 0.5            # alarma del controlador a 2 Hz


# ---------------------------------------------------------------------------
# Transporte XML-RPC con tiempos de espera (ver Guia_ServoJ_AN5.pdf, sección 4.1)
# ---------------------------------------------------------------------------
# xmlrpc.client abre un TCP nuevo por llamada y NO tiene timeout: una llamada colgada
# congelaba el hilo que la hacía. Medido en este controlador: ~1 de cada 700 llamadas
# queda sin respuesta (> 0.5 s), mientras que una conexión nueva responde en 2-5 ms.
# En la telemetría del 2026-11-27 se vieron 168 huecos > 300 ms y 25 > 1 s en 26 min.
# Si se pierde el SYN/SYN-ACK, Linux no lo reenvía hasta 1 s después: por eso la
# conexión tiene su propio timeout corto y varios intentos inmediatos.
class _FastConnectHTTPConnection(http.client.HTTPConnection):
    def __init__(self, host, connect_timeout, read_timeout, attempts):
        super().__init__(host, timeout=read_timeout)
        self._connect_timeout = connect_timeout
        self._attempts = max(1, attempts)

    def connect(self):
        last = None
        for _ in range(self._attempts):
            try:
                self.sock = socket.create_connection((self.host, self.port), self._connect_timeout)
                break
            except (TimeoutError, socket.timeout) as e:   # SYN/SYN-ACK perdido: reintentar ya
                last = e
        else:
            raise last
        self.sock.settimeout(self.timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)


class _TimeoutTransport(xmlrpc.client.Transport):
    def __init__(self, timeout, connect_timeout=0.1, connect_attempts=3):
        super().__init__()
        self._timeout = timeout
        self._connect_timeout = min(connect_timeout, timeout)
        self._connect_attempts = connect_attempts

    def make_connection(self, host):
        if self._connection and host == self._connection[0]:
            return self._connection[1]
        chost, self._extra_headers, _x509 = self.get_host_info(host)
        self._connection = host, _FastConnectHTTPConnection(
            chost, self._connect_timeout, self._timeout, self._connect_attempts)
        return self._connection[1]


# Clase que representa el Robot FRC
class FRCRobot:
    """
    Cliente XML-RPC del controlador. Cada hilo debe usar SU PROPIA instancia:
    xmlrpc.client.ServerProxy no es seguro entre hilos.
    """

    def __init__(self, ip, timeout=0.4, connect_timeout=0.1, connect_attempts=3,
                 fast_timeout=0.05, fast_retries=3):
        # Dirección del servidor XML-RPC
        self.server_url = f"http://{ip}:20003/RPC2"
        # Lecturas frecuentes: timeout de RESPUESTA corto y reintento inmediato por una conexión nueva
        self._fast_retries = max(1, fast_retries)
        self.fast_client = xmlrpc.client.ServerProxy(
            self.server_url, allow_none=True,
            transport=_TimeoutTransport(fast_timeout, min(connect_timeout, fast_timeout), connect_attempts))
        # Cliente normal (consultas puntuales)
        self.client = xmlrpc.client.ServerProxy(
            self.server_url, allow_none=True,
            transport=_TimeoutTransport(timeout, connect_timeout, connect_attempts))
        self.fast_retries_used = 0   # reintentos que resolvieron una llamada colgada (diagnóstico)
        self.lecturas_descartadas = 0
        self._last_err_time = 0.0

    def _aviso(self, texto):
        now = time.monotonic()
        if now - self._last_err_time >= 5.0:
            self._last_err_time = now
            print(texto)

    # Llamada con reintento por conexión nueva (mismos argumentos: solo para LECTURAS)
    def _fast_call(self, method, *args):
        last = None
        for attempt in range(self._fast_retries):
            try:
                result = getattr(self.fast_client, method)(*args)
                if attempt:
                    self.fast_retries_used += 1
                return result
            except (TimeoutError, socket.timeout, OSError, http.client.HTTPException) as e:
                last = e   # el transporte ya cerró esa conexión; la siguiente es nueva
        raise last

    # Método para obtener las posiciones de las articulaciones (grados) o None
    def get_joint_positions(self):
        try:
            joint_pos = self._fast_call('GetActualJointPosDegree', 1)
        except Exception as e:
            self._aviso(f"[AVISO XML-RPC] Sin respuesta de posiciones articulares ({self.server_url}): {e}")
            return None
        # La respuesta es [codigo_error, j1..j6]: una respuesta con error o incompleta no es la posición real
        if not isinstance(joint_pos, (list, tuple)) or len(joint_pos) < 7 or int(joint_pos[0]) != 0:
            self.lecturas_descartadas += 1
            self._aviso(f"[AVISO XML-RPC] Lectura articular descartada: {joint_pos!r}")
            return None
        joints = [float(v) for v in joint_pos[1:7]]
        if any(v != v or abs(v) > 360.0 for v in joints):          # NaN o fuera de rango
            self.lecturas_descartadas += 1
            self._aviso(f"[AVISO XML-RPC] Lectura articular descartada (valores inválidos): {joints!r}")
            return None
        if all(abs(v) < 1e-6 for v in joints):                      # seis ceros = respuesta vacía
            self.lecturas_descartadas += 1
            self._aviso("[AVISO XML-RPC] Lectura articular descartada: seis ceros exactos")
            return None
        return [round(pos, 2) for pos in joints]

    # Método para obtener el código de error activo del controlador: (maincode, subcode) o None
    def get_error_code(self, rapido=False):
        try:
            res = self._fast_call('GetRobotErrorCode') if rapido else self.client.GetRobotErrorCode()
            return int(res[1]), int(res[2])
        except Exception as e:
            self._aviso(f"[AVISO XML-RPC] No se pudo leer GetRobotErrorCode: {e}")
            return None

    # Método para obtener la posición cartesiana (mm y grados) o None
    def get_cartesian_position(self):
        try:
            cart_pos = self._fast_call('GetActualTCPPose', 1)
            if not isinstance(cart_pos, (list, tuple)) or len(cart_pos) < 7 or int(cart_pos[0]) != 0:
                return None
            return {
                'x': round(cart_pos[1], 2),
                'y': round(cart_pos[2], 2),
                'z': round(cart_pos[3], 2),
                'rx': round(cart_pos[4], 2),
                'ry': round(cart_pos[5], 2),
                'rz': round(cart_pos[6], 2)
            }
        except Exception as e:
            self._aviso(f"[AVISO XML-RPC] Sin respuesta de posición cartesiana ({self.server_url}): {e}")
            return None


# Clase que publica la información del Robot a través de ROS2
class RobotPublisher(Node):
    def __init__(self):
        super().__init__('robot_publisher')
        self.joint_publisher_ = self.create_publisher(String, 'current_joint_position', 10)
        self.cartesian_publisher_ = self.create_publisher(String, 'current_cartesian_position', 10)
        # Resultado de cada comando de /api_command: "OK|cmd|res|" o "FAIL|cmd|res|maincode,subcode"
        self.result_publisher_ = self.create_publisher(String, 'api_command_result', 10)
        # Alarma activa del controlador "maincode,subcode" ("0,0" = sin alarma), publicada a 2 Hz
        self.error_publisher_ = self.create_publisher(String, 'robot_error_code', 10)
        self._ultimo_error = None
        self._telemetria_activa = False

        # Una instancia de FRCRobot por hilo (ServerProxy no es seguro entre hilos):
        #   self.robot       -> executor de ROS (consulta de error tras un comando rechazado)
        #   self._poll_robot -> hilo de sondeo de telemetría y alarma (_poll_loop)
        #   TCPServer        -> su propia instancia en sus hilos
        self.robot = FRCRobot(ROBOT_IP)
        self._poll_robot = FRCRobot(ROBOT_IP)

        # Servidor TCP (heredado del proyecto base) con su propio cliente
        self.tcp_server = TCPServer(FRCRobot(ROBOT_IP))
        self.tcp_server_thread = threading.Thread(target=self.tcp_server.start_server, daemon=True)
        self.tcp_server_thread.start()

        # Cliente del servicio de comandos ROSCmdInterface
        self.client = self.create_client(ROSCmdInterface, '/FR_ROS_API_service')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Esperando servicio /FR_ROS_API_service (ejecuta ros2_cmd_server)...')
        self.get_logger().info('[OK] Conectado a /FR_ROS_API_service. Listo para recibir comandos en /api_command.')
        # Suscripción a 'api_command' (cola amplia para ráfagas)
        self.subscription = self.create_subscription(String, 'api_command', self.listener_callback, 100)

        # Hilo dedicado de sondeo: la lectura del robot (que puede tardar o colgarse) nunca
        # bloquea el executor de ROS 2 ni el despacho de /api_command.
        self._poll_activo = True
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    # ------------------------------------------------------------------
    # Hilo de sondeo: juntas 50 Hz, pose TCP ~17 Hz, alarma 2 Hz
    # ------------------------------------------------------------------
    def _poll_loop(self):
        robot = self._poll_robot
        siguiente = time.monotonic()
        ciclo = 0
        ultimo_error_t = 0.0
        ultimo_diag = time.monotonic()
        while self._poll_activo and rclpy.ok():
            try:
                joint_positions = robot.get_joint_positions()
                if joint_positions:
                    msg = String()
                    msg.data = ','.join(map(str, joint_positions))
                    self.joint_publisher_.publish(msg)

                cartesian_position = None
                if ciclo % CICLOS_POR_CARTESIANO == 0:
                    cartesian_position = robot.get_cartesian_position()
                    if cartesian_position:
                        msg_c = String()
                        msg_c.data = ','.join(map(str, [
                            cartesian_position['x'], cartesian_position['y'], cartesian_position['z'],
                            cartesian_position['rx'], cartesian_position['ry'], cartesian_position['rz']
                        ]))
                        self.cartesian_publisher_.publish(msg_c)

                if joint_positions and not self._telemetria_activa:
                    self._telemetria_activa = True
                    self.get_logger().info(
                        f"[OK] Telemetría FR5 activa (50 Hz, hilo dedicado) | J=[{','.join(map(str, joint_positions))}]")
                elif not joint_positions and self._telemetria_activa:
                    self._telemetria_activa = False
                    self.get_logger().warning("[AVISO] Telemetría FR5 interrumpida temporalmente.")

                ahora = time.monotonic()
                if ahora - ultimo_error_t >= PERIODO_ERROR_S:
                    ultimo_error_t = ahora
                    self._publicar_error(robot.get_error_code(rapido=True))

                if ahora - ultimo_diag >= 60.0:
                    ultimo_diag = ahora
                    if robot.fast_retries_used or robot.lecturas_descartadas:
                        self.get_logger().info(
                            f"[DIAG XML-RPC] últimos 60 s: {robot.fast_retries_used} llamadas colgadas "
                            f"resueltas con reintento, {robot.lecturas_descartadas} lecturas descartadas")
                        robot.fast_retries_used = 0
                        robot.lecturas_descartadas = 0
            except Exception as e:
                self.get_logger().error(f"Error en _poll_loop: {e}")

            ciclo += 1
            siguiente += PERIODO_TELEMETRIA_S
            espera = siguiente - time.monotonic()
            if espera > 0:
                time.sleep(espera)
            else:
                siguiente = time.monotonic()   # atrasado: no acumular ciclos perdidos

    def _publicar_error(self, err):
        if err is None:
            return
        texto = f"{err[0]},{err[1]}"
        if texto != self._ultimo_error:
            if texto != "0,0":
                self.get_logger().error(f'[ALARMA CONTROLADOR] maincode={err[0]} subcode={err[1]}')
            elif self._ultimo_error is not None:
                self.get_logger().info('[ALARMA CONTROLADOR] Alarma borrada (0,0)')
            self._ultimo_error = texto
        msg = String()
        msg.data = texto
        self.error_publisher_.publish(msg)

    # ------------------------------------------------------------------
    # Puente /api_command -> servicio /FR_ROS_API_service
    # ------------------------------------------------------------------
    def listener_callback(self, msg):
        command = msg.data
        self.get_logger().info(f'[API CMD] -> {command}')
        self.send_request(command)

    def send_request(self, command):
        req = ROSCmdInterface.Request()
        req.cmd_str = command
        self.future = self.client.call_async(req)
        self.future.add_done_callback(lambda fut, cmd=command: self.service_response_callback(fut, cmd))

    def service_response_callback(self, future, cmd=""):
        try:
            response = future.result()
            res = str(response.cmd_res).strip()
            if res in ("0", "-1"):
                err_txt = ""
                if cmd.startswith(MOTION_COMMANDS):
                    # Un movimiento rechazado deja normalmente al controlador en error:
                    # consultar el código para poder informarlo a Run_node / Unity.
                    err = self.robot.get_error_code()
                    if err is not None:
                        err_txt = f"{err[0]},{err[1]}"
                self.get_logger().warning(
                    f'[API RES] <- {cmd} devolvió código {res}'
                    + (f' | Error controlador maincode={err_txt.replace(",", " subcode=")}' if err_txt else '')
                )
                self._publicar_resultado(f"FAIL|{cmd}|{res}|{err_txt}")
            else:
                self.get_logger().info(f'[API RES] <- {cmd}: OK ({res})')
                self._publicar_resultado(f"OK|{cmd}|{res}|")
        except Exception as e:
            self.get_logger().error(f'[API ERROR] Fallo en "{cmd}": {e}')
            self._publicar_resultado(f"FAIL|{cmd}|exception|")

    def _publicar_resultado(self, texto):
        msg = String()
        msg.data = texto
        self.result_publisher_.publish(msg)

    def destroy_node(self):
        self._poll_activo = False
        super().destroy_node()


# Clase que implementa un servidor TCP para enviar datos del robot (heredado del proyecto base)
class TCPServer:
    def __init__(self, robot, host='0.0.0.0', port=20003):
        self.robot = robot
        self.host = host
        self.port = port
        self._lock = threading.Lock()   # varios clientes TCP comparten esta instancia de FRCRobot

    def start_server(self):
        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server_socket.bind((self.host, self.port))
        server_socket.listen(1)
        print(f"Servidor TCP escuchando en {self.host}:{self.port}")
        while True:
            client_socket, addr = server_socket.accept()
            print(f"Conexión aceptada de {addr}")
            threading.Thread(target=self.handle_client, args=(client_socket,), daemon=True).start()

    def handle_client(self, client_socket):
        with client_socket:
            while True:
                try:
                    with self._lock:
                        joint_positions = self.robot.get_joint_positions()
                        cartesian_position = self.robot.get_cartesian_position()
                    if joint_positions:
                        joint_data = ','.join(map(str, joint_positions))
                        client_socket.sendall(f"Joint Positions: {joint_data}\n".encode('utf-8'))
                    if cartesian_position:
                        cart_data = ','.join(map(str, [
                            cartesian_position['x'], cartesian_position['y'], cartesian_position['z'],
                            cartesian_position['rx'], cartesian_position['ry'], cartesian_position['rz']
                        ]))
                        client_socket.sendall(f"Cartesian Position: {cart_data}\n".encode('utf-8'))
                    time.sleep(0.02)
                except Exception as e:
                    print(f"Error manejando cliente TCP: {e}")
                    break


def main(args=None):
    rclpy.init(args=args)
    robot_publisher = RobotPublisher()
    try:
        rclpy.spin(robot_publisher)
    except KeyboardInterrupt:
        pass
    finally:
        robot_publisher.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
