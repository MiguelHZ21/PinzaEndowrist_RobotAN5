#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ***************************************************************
# Autores:    Miguel Hernandez (miguelhernandez@unicauca.edu.co)
#             Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
# ***************************************************************
"""
probar_pinza.py — Utilidad interactiva para probar el movimiento de los servomotores
de la pinza EndoWrist (shaft y wrist) a través de tópicos ROS 2.

Publica en /endowrist_command y escucha /current_endowrist_position.
"""

import sys
import time
import argparse
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import String


def qos_volatile():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class ProbarPinzaNode(Node):
    def __init__(self, shaft: float, wrist: float, jaw_dx: float = 0.0, jaw_sx: float = 0.0, move_time: float = 2.0):
        super().__init__("probar_pinza_node")
        self.pub = self.create_publisher(String, "/endowrist_command", qos_volatile())
        self.sub = self.create_subscription(String, "/current_endowrist_position", self._sub_cb, qos_volatile())
        self.target = (shaft, wrist, jaw_dx, jaw_sx)
        self.move_time = move_time
        self.last_real = None

    def _sub_cb(self, msg: String):
        try:
            vals = [float(x.strip()) for x in msg.data.split(",")]
            self.last_real = vals
        except Exception:
            pass

    def enviar(self):
        msg = String()
        # Se envia "shaft,wrist,jaw_dx,jaw_sx,tiempo"
        msg.data = f"{self.target[0]:.2f},{self.target[1]:.2f},{self.target[2]:.2f},{self.target[3]:.2f},{self.move_time:.2f}"
        self.pub.publish(msg)
        print(f"\n[ENVIADO A /endowrist_command] -> shaft={self.target[0]:.1f}°, wrist={self.target[1]:.1f}°, jaw_dx={self.target[2]:.1f}°, jaw_sx={self.target[3]:.1f}° (Tiempo: {self.move_time:.1f}s)")


def main():
    parser = argparse.ArgumentParser(description="Envio manual de prueba para pinza EndoWrist Xi.")
    parser.add_argument("--shaft", type=float, default=30.0, help="Angulo shaft en grados [-180, 180]")
    parser.add_argument("--wrist", type=float, default=-20.0, help="Angulo wrist en grados [-70, 70]")
    parser.add_argument("--jaw", type=float, default=0.0, help="Angulo apertura mandibulas [-60, 60]")
    parser.add_argument("--tiempo", type=float, default=2.0, help="Tiempo de movimiento en segundos (ej. 2.0 o 4.0)")
    parser.add_argument("--duracion", type=float, default=3.5, help="Segundos a escuchar la respuesta")
    args = parser.parse_args()

    rclpy.init()
    node = ProbarPinzaNode(args.shaft, args.wrist, args.jaw, args.jaw, move_time=args.tiempo)

    # Dar un instante para descubrir publicadores/suscriptores
    t0 = time.time()
    while time.time() - t0 < 0.5:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.enviar()

    print(f"\nEscuchando telemetría en /current_endowrist_position durante {args.duracion}s...")
    t_end = time.time() + args.duracion
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.last_real:
            print(f"  Real recibido: shaft={node.last_real[0]:6.2f}°, wrist={node.last_real[1]:6.2f}°, jaw_dx={node.last_real[2]:6.2f}°, jaw_sx={node.last_real[3]:6.2f}°", end="\r")

    print("\n\nPrueba finalizada.")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

