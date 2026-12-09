#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
grabar_telemetria.py — Grabador completo de telemetría y actividad ROS 2 (5 min)
================================================================================

Se suscribe a toda la actividad del robot y de la interfaz durante la prueba:
  - /current_joint_position        (posiciones articulares reales a 50 Hz)
  - /current_cartesian_position    (pose cartesiana real del TCP a 50 Hz)
  - /current_endowrist_position    (posición de la pinza si está activa)
  - /api_command                   (comandos JNTPoint, CARTPoint, MoveJ, MoveL, Stop, etc.)
  - /input_cartesian_position      (solicitudes IK desde Unity + semilla)
  - /output_joint_position         (soluciones IK calculadas por Python)
  - /input_joint_position          (solicitudes MGD desde Unity Articular)
  - /output_cartesian_position     (resultados MGD de Unity)
  - /endowrist_command             (comandos enviados a la pinza)
  - /input_cartesian_path          (archivos TXT enviados al robot real)
  - /input_cartesian_path_preview  (archivos TXT enviados a Preview)
  - /ik_status                     (diagnósticos y estados de Run_node.py)

Guarda los datos sincronizados a 50 Hz en un archivo CSV durante 5 minutos
(300 segundos por defecto).

Uso:
    source /opt/ros/humble/setup.bash
    python3 grabar_telemetria.py
"""

import argparse
import csv
import os
import sys
import time
from datetime import datetime

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    sys.exit("Falta ROS 2 (rclpy). Ejecuta: source /opt/ros/humble/setup.bash")


def _parse_n_floats(texto: str, n: int):
    """Convierte una cadena separada por comas en lista de n floats o retorna None."""
    partes = [p.strip() for p in texto.split(",") if p.strip() != ""]
    if len(partes) < n:
        return None
    try:
        return [float(x) for x in partes[:n]]
    except ValueError:
        return None


class GrabadorTelemetria(Node):
    """Nodo ROS 2 que registra toda la telemetría y comandos del robot en CSV."""

    def __init__(self, duracion_s: float, ruta_csv: str) -> None:
        super().__init__("grabador_telemetria")
        self.duracion_s = duracion_s
        self.ruta_csv = ruta_csv

        self.ult_joints = None
        self.ult_cart = None
        self.ult_pinza = [0.0, 0.0, 0.0, 0.0]

        # Últimos comandos/eventos registrados y cola de eventos ocurridos en el tick actual
        self.ult_api_cmd = ""
        self.ult_ik_in = ""
        self.ult_ik_out = ""
        self.ult_mgd_in = ""
        self.ult_mgd_out = ""
        self.ult_pinza_cmd = ""
        self.ult_txt_path = ""
        self.ult_ik_status = ""
        self.eventos_tick = []

        self.muestras = 0
        self.t_inicio = time.monotonic()
        self.ultimo_reporte = self.t_inicio
        self.finalizado = False

        self.archivo = open(self.ruta_csv, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.archivo)
        self.writer.writerow([
            "tiempo_s", "timestamp_iso",
            "j1_deg", "j2_deg", "j3_deg", "j4_deg", "j5_deg", "j6_deg",
            "x_mm", "y_mm", "z_mm", "rx_deg", "ry_deg", "rz_deg",
            "pinza_shaft_deg", "pinza_wrist_deg", "pinza_jaw_dx_deg", "pinza_jaw_sx_deg",
            "api_command", "ik_input", "ik_output",
            "mgd_input", "mgd_output", "pinza_command",
            "txt_path", "ik_status", "eventos_en_tick",
        ])

        # Suscripciones de telemetría
        self.create_subscription(String, "/current_joint_position", self._cb_joints, 20)
        self.create_subscription(String, "/current_cartesian_position", self._cb_cart, 20)
        self.create_subscription(String, "/current_endowrist_position", self._cb_pinza, 20)

        # Suscripciones a todos los comandos y acciones del usuario
        self.create_subscription(String, "/api_command", self._cb_api_cmd, 50)
        self.create_subscription(String, "/input_cartesian_position", self._cb_ik_in, 20)
        self.create_subscription(String, "/output_joint_position", self._cb_ik_out, 20)
        self.create_subscription(String, "/input_joint_position", self._cb_mgd_in, 20)
        self.create_subscription(String, "/output_cartesian_position", self._cb_mgd_out, 20)
        self.create_subscription(String, "/endowrist_command", self._cb_pinza_cmd, 20)
        self.create_subscription(String, "/input_cartesian_path", self._cb_txt_path, 10)
        self.create_subscription(String, "/input_cartesian_path_preview", self._cb_txt_preview, 10)
        self.create_subscription(String, "/ik_status", self._cb_ik_status, 20)
        self.create_subscription(String, "/api_command_result", self._cb_api_result, 50)
        self.create_subscription(String, "/robot_error_code", self._cb_robot_error, 20)
        self.create_subscription(String, "/trajectory_state", self._cb_traj_state, 20)
        self.ult_error_code = "0,0"

        # Timer a 50 Hz (cada 20 ms) para escribir filas alineadas
        self.create_timer(0.02, self._cb_tick)

        self.get_logger().info(
            f"Grabando TODO (telemetría + comandos) durante {self.duracion_s:.0f} s "
            f"({self.duracion_s / 60.0:.1f} min) en: {self.ruta_csv}"
        )

    def _cb_joints(self, msg: String) -> None:
        vals = _parse_n_floats(msg.data, 6)
        if vals is not None:
            self.ult_joints = vals

    def _cb_cart(self, msg: String) -> None:
        vals = _parse_n_floats(msg.data, 6)
        if vals is not None:
            self.ult_cart = vals

    def _cb_pinza(self, msg: String) -> None:
        vals = _parse_n_floats(msg.data, 4)
        if vals is not None:
            self.ult_pinza = vals

    def _cb_api_cmd(self, msg: String) -> None:
        self.ult_api_cmd = msg.data.strip()
        self.eventos_tick.append(f"API:{self.ult_api_cmd}")

    def _cb_ik_in(self, msg: String) -> None:
        self.ult_ik_in = msg.data.strip()
        self.eventos_tick.append(f"IK_IN:{self.ult_ik_in}")

    def _cb_ik_out(self, msg: String) -> None:
        self.ult_ik_out = msg.data.strip()
        self.eventos_tick.append(f"IK_OUT:{self.ult_ik_out}")

    def _cb_mgd_in(self, msg: String) -> None:
        self.ult_mgd_in = msg.data.strip()
        self.eventos_tick.append(f"MGD_IN:{self.ult_mgd_in}")

    def _cb_mgd_out(self, msg: String) -> None:
        self.ult_mgd_out = msg.data.strip()
        self.eventos_tick.append(f"MGD_OUT:{self.ult_mgd_out}")

    def _cb_pinza_cmd(self, msg: String) -> None:
        self.ult_pinza_cmd = msg.data.strip()
        self.eventos_tick.append(f"PINZA_CMD:{self.ult_pinza_cmd}")

    def _cb_txt_path(self, msg: String) -> None:
        self.ult_txt_path = msg.data.strip()
        self.eventos_tick.append(f"TXT_RUN:{self.ult_txt_path}")

    def _cb_txt_preview(self, msg: String) -> None:
        self.ult_txt_path = f"PREVIEW:{msg.data.strip()}"
        self.eventos_tick.append(self.ult_txt_path)

    def _cb_ik_status(self, msg: String) -> None:
        self.ult_ik_status = msg.data.strip()
        self.eventos_tick.append(f"STATUS:{self.ult_ik_status}")

    def _cb_api_result(self, msg: String) -> None:
        res = msg.data.strip()
        if res.startswith("FAIL"):
            self.eventos_tick.append(f"API_RES:{res}")

    def _cb_robot_error(self, msg: String) -> None:
        err = msg.data.strip()
        if err and err != self.ult_error_code:
            self.ult_error_code = err
            self.eventos_tick.append(f"ROBOT_ERR:{err}")

    def _cb_traj_state(self, msg: String) -> None:
        self.eventos_tick.append(f"TRAJ_STATE:{msg.data.strip()}")

    def _cb_tick(self) -> None:
        if self.finalizado:
            return

        ahora = time.monotonic()
        transcurrido = ahora - self.t_inicio

        if transcurrido >= self.duracion_s:
            self.finalizado = True
            self.archivo.flush()
            self.get_logger().info(
                f"Grabación de 5 minutos completada ({self.muestras} muestras en {self.duracion_s:.1f} s). "
                f"Archivo: {self.ruta_csv}"
            )
            return

        # Grabar fila si hay telemetría o si ocurrió algún comando/evento en este instante
        if (self.ult_joints is not None and self.ult_cart is not None) or self.eventos_tick:
            iso = datetime.now().isoformat(timespec="milliseconds")
            j_vals = [f"{v:.4f}" for v in self.ult_joints] if self.ult_joints is not None else ["", "", "", "", "", ""]
            c_vals = [f"{v:.4f}" for v in self.ult_cart] if self.ult_cart is not None else ["", "", "", "", "", ""]
            p_vals = [f"{v:.4f}" for v in self.ult_pinza]
            ev_str = " | ".join(self.eventos_tick)
            self.eventos_tick.clear()

            fila = (
                [f"{transcurrido:.3f}", iso]
                + j_vals
                + c_vals
                + p_vals
                + [
                    self.ult_api_cmd,
                    self.ult_ik_in,
                    self.ult_ik_out,
                    self.ult_mgd_in,
                    self.ult_mgd_out,
                    self.ult_pinza_cmd,
                    self.ult_txt_path,
                    self.ult_ik_status,
                    ev_str,
                ]
            )
            self.writer.writerow(fila)
            self.muestras += 1
            if self.muestras % 50 == 0:
                self.archivo.flush()

        if ahora - self.ultimo_reporte >= 5.0:
            self.ultimo_reporte = ahora
            if self.ult_joints is None or self.ult_cart is None:
                self.get_logger().warn(
                    f"[{transcurrido:5.1f}/{self.duracion_s:.0f} s] "
                    "Esperando telemetría de /current_joint_position y /current_cartesian_position..."
                )
            else:
                self.get_logger().info(
                    f"[{transcurrido:5.1f}/{self.duracion_s:.0f} s] "
                    f"Muestras guardadas: {self.muestras} | Último cmd: {self.ult_api_cmd or 'ninguno'}"
                )

    def cerrar(self) -> None:
        if not self.archivo.closed:
            self.archivo.flush()
            self.archivo.close()


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Graba toda la telemetría y comandos del robot AN5 en CSV (por defecto 300 s = 5 min)."
    )
    ap.add_argument(
        "--duracion", type=float, default=300.0,
        help="Duración de la grabación en segundos (por defecto: 300 = 5 minutos)."
    )
    ap.add_argument(
        "--salida", type=str, default=None,
        help="Ruta del archivo CSV de salida (opcional)."
    )
    args = ap.parse_args()

    if args.salida:
        ruta_csv = args.salida
    else:
        nombre = f"telemetria_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        ruta_csv = os.path.join(os.path.dirname(os.path.abspath(__file__)), nombre)

    rclpy.init()
    nodo = GrabadorTelemetria(duracion_s=args.duracion, ruta_csv=ruta_csv)
    try:
        while rclpy.ok() and not nodo.finalizado:
            rclpy.spin_once(nodo, timeout_sec=0.05)
    except KeyboardInterrupt:
        nodo.get_logger().info(
            f"Grabación detenida por el usuario ({nodo.muestras} muestras guardadas)."
        )
    finally:
        nodo.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

