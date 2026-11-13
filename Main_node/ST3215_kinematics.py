#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ***************************************************************
# Autores:    Miguel Hernandez (miguelhernandez@unicauca.edu.co)
#             Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
# ***************************************************************
"""
ST3215_kinematics.py — Nodo ROS 2 y Puente Serie para Servomotores Waveshare ST3215 (ESP32)
==========================================================================================

Gestiona la comunicacion bidireccional entre ROS 2 y el bus serie de los servomotores
inteligentes ST3215 a traves de la tarjeta controladora ESP32.

Topicos ROS 2:
  - Suscripcion: /endowrist_command (std_msgs/msg/String)
      Entrada en GRADOS: "shaft,wrist,jaw_dx,jaw_sx"
  - Publicacion: /current_endowrist_position (std_msgs/msg/String)
      Salida en GRADOS: "shaft,wrist,jaw_dx,jaw_sx"

Protocolo UART con Firmware ESP32 (115200 baudios):
  - Envio: "<id1>/<ang1>;<id2>/<ang2>\n" (grados de servo: 0.0° - 360.0°, centro = 180.0°)
  - Recepcion telemetria (40 Hz): "[ID:1] Obj:... | Pos:180.00* (2048p) | ..."

Servos activos:
  - Por defecto: ID 1 (shaft) e ID 2 (wrist).
  - Preparado y configurable para los 4 servos (ID 1: shaft, ID 2: wrist, ID 3: jaw_dx, ID 4: jaw_sx).
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import re
import sys
import threading
import time
from typing import Dict, List, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

try:
    import serial
except ImportError:
    serial = None

# Expresion regular para extraer posicion real del stream de telemetria del ESP32
STREAM_PATTERN = re.compile(
    r"\[ID:(?P<id>\d+)\]\s*"
    r"Obj:(?P<obj>[\d\.\-]+)\*?\s*\|\s*"
    r"Pos:(?P<pos>[\d\.\-]+)\*?\s*\((?P<step>\d+)p\)",
    re.IGNORECASE,
)


def _qos_comandos(profundidad: int = 10) -> QoSProfile:
    """QoS VOLATILE para compatibilidad total con Unity y nodos ROS 2."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=profundidad,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class ST3215Kinematics:
    """
    Conversion directa entre coordenadas articulares de la pinza EndoWrist Xi
    (centradas en 0° en Unity) y los angulos absolutos de los servomotores ST3215
    (centrados en 180.0° / 2048 pasos en el ESP32).
    """

    # Limites angulares de la pinza quirurgica (en grados)
    RANGOS_PINZA = {
        "shaft": (-180.0, 180.0),
        "wrist": (-70.0, 70.0),
        "jaw_dx": (-60.0, 60.0),
        "jaw_sx": (-60.0, 60.0),
    }

    # Centro geometrico por defecto del ST3215 (paso 2048 de 4095 = 180.0°)
    SERVO_HOME_DEG = 180.0

    def __init__(self, signos: Dict[int, float] | None = None, offsets: Dict[int, float] | None = None) -> None:
        # Factores de direccion (+1.0 o -1.0) para ajustar el sentido fisico de giro
        self.signos = signos or {1: 1.0, 2: 1.0, 3: 1.0, 4: 1.0}
        # Posicion de centro/calibracion de cada servo
        self.offsets = offsets or {1: self.SERVO_HOME_DEG, 2: self.SERVO_HOME_DEG, 3: self.SERVO_HOME_DEG, 4: self.SERVO_HOME_DEG}

    def pinza_a_servos(self, shaft: float, wrist: float, jaw_dx: float = 0.0, jaw_sx: float = 0.0) -> Dict[int, float]:
        """Convierte los 4 angulos de la pinza (grados, centro 0) a angulos de servo ST3215 (0.0° a 360.0°)."""
        # Clamp a los limites mecanicos de la pinza
        s_val = max(self.RANGOS_PINZA["shaft"][0], min(self.RANGOS_PINZA["shaft"][1], shaft))
        w_val = max(self.RANGOS_PINZA["wrist"][0], min(self.RANGOS_PINZA["wrist"][1], wrist))
        jdx_val = max(self.RANGOS_PINZA["jaw_dx"][0], min(self.RANGOS_PINZA["jaw_dx"][1], jaw_dx))
        jsx_val = max(self.RANGOS_PINZA["jaw_sx"][0], min(self.RANGOS_PINZA["jaw_sx"][1], jaw_sx))

        # Mapeo directo: servo_deg = offset + signo * pinza_deg
        ang_s1 = self.offsets[1] + (self.signos[1] * s_val)
        ang_s2 = self.offsets[2] + (self.signos[2] * w_val)
        ang_s3 = self.offsets[3] + (self.signos[3] * jdx_val)
        ang_s4 = self.offsets[4] + (self.signos[4] * jsx_val)

        # Restriccion fisica estricta del ST3215 [0.0°, 360.0°]
        return {
            1: max(0.0, min(360.0, ang_s1)),
            2: max(0.0, min(360.0, ang_s2)),
            3: max(0.0, min(360.0, ang_s3)),
            4: max(0.0, min(360.0, ang_s4)),
        }

    def servos_a_pinza(self, servo_angles: Dict[int, float], fallback_pinza: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
        """Convierte los angulos de servo ST3215 a angulos de pinza (grados, centro 0)."""
        shaft = (servo_angles[1] - self.offsets[1]) / self.signos[1] if 1 in servo_angles else fallback_pinza[0]
        wrist = (servo_angles[2] - self.offsets[2]) / self.signos[2] if 2 in servo_angles else fallback_pinza[1]
        jaw_dx = (servo_angles[3] - self.offsets[3]) / self.signos[3] if 3 in servo_angles else fallback_pinza[2]
        jaw_sx = (servo_angles[4] - self.offsets[4]) / self.signos[4] if 4 in servo_angles else fallback_pinza[3]

        return (
            max(self.RANGOS_PINZA["shaft"][0], min(self.RANGOS_PINZA["shaft"][1], shaft)),
            max(self.RANGOS_PINZA["wrist"][0], min(self.RANGOS_PINZA["wrist"][1], wrist)),
            max(self.RANGOS_PINZA["jaw_dx"][0], min(self.RANGOS_PINZA["jaw_dx"][1], jaw_dx)),
            max(self.RANGOS_PINZA["jaw_sx"][0], min(self.RANGOS_PINZA["jaw_sx"][1], jaw_sx)),
        )


class ST3215SerialBridge:
    """
    Maneja la comunicacion serial por USB con el firmware del ESP32 a 115200 baudios.
    Si no encuentra un puerto serie fisico, inicia de forma transparente en modo Mock/Simulado.
    """

    def __init__(self, port: str | None = None, baudrate: int = 115200, mock: bool = False, default_time: float = 2.0) -> None:
        self.baudrate = baudrate
        self.default_time = default_time
        self.lock = threading.Lock()
        self.ser = None
        self.is_mock = mock
        self.port = port

        # Estados leidos de telemetria REAL de los sensores (en grados de servo [0, 360])
        self.servo_positions: Dict[int, float] = {1: 180.0, 2: 180.0, 3: 180.0, 4: 180.0}
        self.target_positions: Dict[int, float] = {1: 180.0, 2: 180.0, 3: 180.0, 4: 180.0}
        self.sensor_online: Dict[int, bool] = {1: False, 2: False, 3: False, 4: False}

        self.running = False
        self.reader_thread = None

    def connect(self) -> bool:
        if self.is_mock or serial is None:
            self.is_mock = True
            print("  [ST3215] Modo SIMULACIÓN activo (hardware virtual).")
            self.running = True
            self.reader_thread = threading.Thread(target=self._mock_telemetry_loop, daemon=True)
            self.reader_thread.start()
            return True

        if not self.port:
            cands = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
            self.port = cands[0] if cands else None

        if not self.port:
            print("  [ST3215] No se detecto puerto /dev/ttyUSB* o /dev/ttyACM*. Conmutando a modo SIMULACION.")
            self.is_mock = True
            self.running = True
            self.reader_thread = threading.Thread(target=self._mock_telemetry_loop, daemon=True)
            self.reader_thread.start()
            return True

        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            self.running = True
            print(f"  [ST3215] Conectado exitosamente al ESP32 en {self.port} a {self.baudrate} baudios.")
            self.reader_thread = threading.Thread(target=self._serial_read_loop, daemon=True)
            self.reader_thread.start()
            return True
        except Exception as e:
            print(f"  [ST3215 AVISO] No se pudo abrir {self.port}: {e}. Conmutando a modo SIMULACION.")
            self.is_mock = True
            self.running = True
            self.reader_thread = threading.Thread(target=self._mock_telemetry_loop, daemon=True)
            self.reader_thread.start()
            return True

    def send_servo_command(self, targets: Dict[int, float], active_ids: List[int], move_time: float | None = None) -> bool:
        """
        Transmite comandos hacia los servomotores con el formato exacto del firmware ESP32:
        <ID>/<ANGULO>/<TIEMPO> (por ejemplo 1/210.0/2.0 o con separador 1/210.0/2;2/160.0/2)
        """
        duracion = move_time if (move_time is not None and move_time > 0.05) else self.default_time

        with self.lock:
            for sid, ang in targets.items():
                self.target_positions[sid] = ang

        cmd_parts = []
        for sid in active_ids:
            if sid in targets:
                cmd_parts.append(f"{sid}/{targets[sid]:.2f}/{duracion:.2f}")

        if not cmd_parts:
            return False

        line = ";".join(cmd_parts) + "\n"

        if self.is_mock:
            return True

        try:
            with self.lock:
                if self.ser and self.ser.is_open:
                    self.ser.write(line.encode("ascii", errors="replace"))
                    self.ser.flush()
                    return True
        except Exception as ex:
            print(f"  [ST3215 ERROR] Fallo al transmitir comando serie: {ex}")
        return False

    def get_positions(self) -> Tuple[Dict[int, float], Dict[int, bool]]:
        with self.lock:
            return dict(self.servo_positions), dict(self.sensor_online)

    def _serial_read_loop(self) -> None:
        """Lee continuamente las lineas de telemetria emitidas por los sensores de los servos a 40 Hz."""
        while self.running:
            try:
                if not self.ser or not self.ser.is_open:
                    time.sleep(0.05)
                    continue

                raw = self.ser.readline().decode("utf-8", errors="replace").strip()
                if not raw:
                    continue

                m = STREAM_PATTERN.search(raw)
                if m:
                    sid = int(m.group("id"))
                    pos_deg = float(m.group("pos"))
                    with self.lock:
                        self.servo_positions[sid] = pos_deg
                        self.sensor_online[sid] = True
            except Exception:
                time.sleep(0.02)

    def _mock_telemetry_loop(self) -> None:
        """Simulador de dinamica de servomotores en ausencia de hardware fisico."""
        while self.running:
            with self.lock:
                for sid in (1, 2, 3, 4):
                    cur = self.servo_positions[sid]
                    target = self.target_positions[sid]
                    diff = target - cur
                    max_step = 3.0
                    if abs(diff) <= max_step:
                        self.servo_positions[sid] = target
                    else:
                        self.servo_positions[sid] += math.copysign(max_step, diff)
                    self.sensor_online[sid] = True
            time.sleep(0.02)

    def close(self) -> None:
        self.running = False
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass


class ST3215Node(Node):
    """
    Nodo ROS 2 para la integracion de los servomotores ST3215 con Unity y el sistema AN5.
    Publica en /current_endowrist_position EXCLUSIVAMENTE los valores leidos de los sensores reales.
    """

    def __init__(self, port: str | None = None, active_ids: List[int] | None = None, mock: bool = False, default_time: float = 2.0) -> None:
        super().__init__("st3215_servo_node")

        self.active_ids = active_ids or [1, 2]
        self.default_time = default_time
        self.kinematics = ST3215Kinematics()
        self.bridge = ST3215SerialBridge(port=port, mock=mock, default_time=default_time)
        self.bridge.connect()

        # Posicion real de la pinza extraida estrictamente de los sensores
        self.real_pinza_deg = [0.0, 0.0, 0.0, 0.0]

        qos = _qos_comandos(profundidad=10)

        # Publicador de posicion real medida hacia Unity y Run_node (/current_endowrist_position)
        self.pub_current = self.create_publisher(String, "/current_endowrist_position", qos)

        # Suscriptor a comandos enviados desde Unity o scripts (/endowrist_command)
        self.sub_command = self.create_subscription(
            String,
            "/endowrist_command",
            self._on_command_received,
            qos,
        )

        # Timer de publicacion de telemetria real a 30 Hz
        self.timer = self.create_timer(1.0 / 30.0, self._publish_telemetry)

        print("\n" + "=" * 65)
        print("   NODO SERVOMOTORES WAVESHARE ST3215 (ROBOT AN5 + ENDOWRIST)")
        print("=" * 65)
        print(f"  · Servos activos: ID {self.active_ids}")
        print(f"  · Puerto serie: {self.bridge.port or 'SIMULADOR MOCK'}")
        print(f"  · Tiempo de viaje por defecto: {self.default_time} s (formato <id>/<ang>/<tiempo>)")
        print(f"  · Tópico de comando: /endowrist_command")
        print(f"  · Tópico de telemetría real: /current_endowrist_position")
        print("=" * 65 + "\n")

    def _on_command_received(self, msg: String) -> None:
        try:
            parts = [float(p.strip()) for p in msg.data.split(",")]
            if len(parts) < 2:
                self.get_logger().warn(f"Comando incompleto recibido: {msg.data}")
                return

            shaft = parts[0]
            wrist = parts[1]
            jaw_dx = parts[2] if len(parts) >= 3 else 0.0
            jaw_sx = parts[3] if len(parts) >= 4 else 0.0
            move_time = parts[4] if len(parts) >= 5 else self.default_time

            # Convertir a angulos de servo ST3215 (0 a 360°, centro 180°)
            target_servos = self.kinematics.pinza_a_servos(shaft, wrist, jaw_dx, jaw_sx)

            # Transmitir por serial al ESP32 con formato <id>/<ang>/<tiempo>
            self.bridge.send_servo_command(target_servos, self.active_ids, move_time=move_time)

            self.get_logger().info(
                f"[COMANDO ENVIADO] Pinza: shaft={shaft:.1f}°, wrist={wrist:.1f}° (Tiempo: {move_time:.1f}s) -> "
                f"Servos: ID1={target_servos[1]:.1f}°, ID2={target_servos[2]:.1f}°"
            )
        except Exception as e:
            self.get_logger().error(f"Error procesando comando: {e}")

    def _publish_telemetry(self) -> None:
        servo_poses, online_status = self.bridge.get_positions()

        # Solo actualizar los grados reales de la pinza con lo que leen los sensores físicos
        if 1 in self.active_ids and online_status.get(1, False):
            self.real_pinza_deg[0] = (servo_poses[1] - self.kinematics.offsets[1]) / self.kinematics.signos[1]

        if 2 in self.active_ids and online_status.get(2, False):
            self.real_pinza_deg[1] = (servo_poses[2] - self.kinematics.offsets[2]) / self.kinematics.signos[2]

        if 3 in self.active_ids and online_status.get(3, False):
            self.real_pinza_deg[2] = (servo_poses[3] - self.kinematics.offsets[3]) / self.kinematics.signos[3]

        if 4 in self.active_ids and online_status.get(4, False):
            self.real_pinza_deg[3] = (servo_poses[4] - self.kinematics.offsets[4]) / self.kinematics.signos[4]

        # Publicar la posición real medida en grados
        msg = String()
        msg.data = f"{self.real_pinza_deg[0]:.4f},{self.real_pinza_deg[1]:.4f},{self.real_pinza_deg[2]:.4f},{self.real_pinza_deg[3]:.4f}"
        self.pub_current.publish(msg)

    def destroy_node(self) -> None:
        self.bridge.close()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Nodo de Control para Servomotores ST3215 de la Pinza EndoWrist.")
    parser.add_argument("--port", type=str, default=None, help="Puerto serie (ej. /dev/ttyUSB0). Auto-detectado si se omite.")
    parser.add_argument("--servos", type=int, nargs="+", default=[1, 2], help="IDs de servomotores activos (por defecto: 1 2).")
    parser.add_argument("--tiempo", type=float, default=2.0, help="Tiempo de viaje por defecto en segundos (formato <id>/<ang>/<tiempo>).")
    parser.add_argument("--mock", action="store_true", help="Forzar modo simulación sin hardware.")
    parsed, _ = parser.parse_known_args()

    rclpy.init(args=args)
    nodo = ST3215Node(port=parsed.port, active_ids=parsed.servos, mock=parsed.mock, default_time=parsed.tiempo)

    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
