#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ***************************************************************
# Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
#             Jhoan Simei Sarria (simei@unicauca.edu.co)
# Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
#             Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
# ***************************************************************
"""
MoveL.py — Ejecutor de trayectorias CARTESIANAS (lanzado por Main_node/fr5_trajectory_manager.py)

Política unificada de 4 reglas:
  1. SIN DELAY              : envío continuo de tramas MoveL con blendR suave confiando en el
                              controlador, sin verificar error ±2°. Solo se detiene e informa en
                              consola si algo falla (alarma del controlador, rechazo -1, caída del
                              servicio o STOP del usuario). Contra los micro saltos:
                                · los puntos que ya están sobre la recta (±0.25 mm, ±0.25°, pinza
                                  ±1°) no generan un MoveL propio: la recta es la misma y el tramo
                                  queda lo bastante largo para suavizar la esquina;
                                · blendR adaptativo = min(--blend, 0.45 · tramo más corto vecino);
                                · como máximo --en-vuelo MoveL pendientes, liberados cuando el robot
                                  pasa de verdad por cada punto.
  2. CON DELAY              : en el paro de cada punto con delay > 0 (blendR = 0) se comprueba si
                              error <= --tol (2.0°) y pinza <= --tol-pinza (2.5°); si no cumple,
                              espera --gracia-delay (5.0 s) y si sigue fuera detiene y aborta.
  3. COMBINADO              : los tramos sin delay corren sin comprobar error; los paros con delay
                              validan <= 2.0° (5 s o abortar), y si siguen puntos sin delay se
                              ejecutan sin comprobación de tolerancia.
  4. LARGAS SIN DELAY (>200): OPCIONAL (--particionar-largas, desactivada por defecto): divide en
                              4 partes con un pequeño delay en cada corte para validar <= 2.0°.

Entradas (escritas por el gestor en AN5_WORKSPACE_DIR):
  python_position.txt            X,Y,Z,Rx,Ry,Rz,speed,delay
  joint_python_position.txt      J1..J6 (grados, IK de Python),speed,delay
  endowrist_python_position.txt  shaft,wrist,jaw_dx,jaw_sx

Salida auxiliar:
  movel_status.txt               resumen de una línea para /trajectory_state

Código de salida: 0 completada | 1 abortada | 2 no se pudo iniciar | 3 detenida por el usuario
"""

import argparse
import csv
import math
import os
import signal
import sys
import time
from collections import deque

import rclpy
from frhal_msgs.srv import ROSCmdInterface
from rclpy.node import Node
from std_msgs.msg import String

EXIT_OK = 0
EXIT_ABORTADO = 1
EXIT_NO_INICIADO = 2
EXIT_STOP = 3

VENTANA_REPOSO_S = 0.6
UMBRAL_REPOSO_DEG = 0.1
ESPERA_MIN_REPOSO_S = 1.0
EDAD_MAX_TELEMETRIA_S = 1.0
VEL_MAX_JUNTA_DEG_S = 180.0
TIMEOUT_MIN_S = 8.0
FACTOR_TIMEOUT = 3.5
TIMEOUT_SERVICIO_S = 5.0
ESPERA_SERVICIO_S = 10.0
ESPERA_RESET_S = 3.0
DQ_MIN_MOVIMIENTO = 0.02
DQ_ROBOT_QUIETO = 1e-3
DP_CAMBIO_PINZA = 0.5

BLEND_CONTINUO_MM = 8.0
MAX_EN_VUELO = 2               # MoveL pendientes en el controlador (con 3-4 hubo timeouts de 3 s el 2026-11-27)
FACTOR_BLEND = 0.45            # blendR <= 45 % del tramo vecino más corto (el FR5 no suaviza más de la mitad)
TOL_COLINEAL_MM = 0.25         # un punto a menos de esto de la recta entre sus vecinos no necesita MoveL propio
TOL_COLINEAL_ORI_DEG = 0.25    # ... si además su orientación es la interpolada (±0.25°)
TOL_COLINEAL_PINZA_DEG = 1.0   # ... y la pinza es la interpolada (±1°)
MAX_TRAMO_FUSION_MM = 60.0     # longitud máxima de un tramo fusionado (mantiene puntos de control)

UMBRAL_TRAYECTORIA_LARGA = 200
PARTICIONES_LARGA = 4
DELAY_PARTICION_S = 0.20


def _en_reposo(historial) -> bool:
    if len(historial) < 2 or historial[-1][0] - historial[0][0] < VENTANA_REPOSO_S * 0.8:
        return False
    n = len(historial[0][1])
    return all(max(h[1][i] for h in historial) - min(h[1][i] for h in historial) <= UMBRAL_REPOSO_DEG
               for i in range(n))


def _max_abs_diff(a, b) -> float:
    return max(abs(x - y) for x, y in zip(a, b))


def _cambio_mandibulas(pinzas, i: int) -> bool:
    n = len(pinzas)
    antes = i > 0 and _max_abs_diff(pinzas[i][2:4], pinzas[i - 1][2:4]) > DP_CAMBIO_PINZA
    despues = i < n - 1 and _max_abs_diff(pinzas[i + 1][2:4], pinzas[i][2:4]) > DP_CAMBIO_PINZA
    return bool(antes or despues)


def _pinza_con_robot_quieto(joints, pinzas, i: int) -> bool:
    if i == 0:
        return False
    return (_max_abs_diff(joints[i], joints[i - 1]) <= DQ_ROBOT_QUIETO
            and _max_abs_diff(pinzas[i], pinzas[i - 1]) > DP_CAMBIO_PINZA)


def _dist(a, b) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a[:3], b[:3])))


def _dif_ang(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def _interpolable(points, pinzas, a: int, j: int, m: int, con_pinza: bool, tol_mm: float) -> bool:
    """True si el punto m coincide (dentro de tolerancia) con la recta MoveL a -> j en pose y pinza."""
    pa, pj, pm = points[a], points[j], points[m]
    d = [pj[i] - pa[i] for i in range(3)]
    l2 = sum(c * c for c in d)
    if l2 < 1e-12:
        t = 0.0
    else:
        t = max(0.0, min(1.0, sum((pm[i] - pa[i]) * d[i] for i in range(3)) / l2))
    proy = [pa[i] + t * d[i] for i in range(3)]
    if _dist(pm, proy) > tol_mm:
        return False
    for i in range(3, 6):
        ang_interp = pa[i] + t * ((pj[i] - pa[i] + 180.0) % 360.0 - 180.0)
        if _dif_ang(pm[i], ang_interp) > TOL_COLINEAL_ORI_DEG:
            return False
    if con_pinza:
        for i in range(4):
            if abs(pinzas[m][i] - (pinzas[a][i] + t * (pinzas[j][i] - pinzas[a][i]))) > TOL_COLINEAL_PINZA_DEG:
                return False
    return True


def _puntos_a_enviar(points, pinzas, es_parada, con_pinza: bool, tol_mm: float) -> list[bool]:
    """
    Decide qué puntos sin delay generan un MoveL propio. Un punto intermedio que ya está sobre la
    recta entre sus vecinos (pose ±TOL_COLINEAL, pinza ±1°) no cambia la trayectoria de MoveL, pero
    sí la parte en tramos cortísimos donde el controlador no puede suavizar (micro saltos).
    Los puntos de parada (delay, pinza, vértices, final) se envían siempre.
    """
    n = len(points)
    enviar = [True] * n
    if tol_mm <= 0.0 or n < 3:
        return enviar
    a = 0
    while a < n - 1:
        mejor = a + 1
        j = a + 1
        while j < n:
            if _dist(points[a], points[j]) > MAX_TRAMO_FUSION_MM:
                break
            if points[j][6] != points[a + 1][6]:          # cambia la velocidad: no fusionar
                break
            if not all(_interpolable(points, pinzas, a, j, m, con_pinza, tol_mm) for m in range(a + 1, j)):
                break
            mejor = j
            if es_parada[j]:
                break
            j += 1
        for m in range(a + 1, mejor):
            enviar[m] = False
        a = mejor
    return enviar


def _blend_adaptativo(points, enviar, es_parada, blend_max: float) -> list[float]:
    """blendR por punto = min(blend_max, FACTOR_BLEND · tramo vecino más corto); 0 en paradas."""
    idx = [k for k in range(len(points)) if enviar[k]]
    blends = [0.0] * len(points)
    for pos, k in enumerate(idx):
        if es_parada[k]:
            continue
        tramos = []
        if pos > 0:
            tramos.append(_dist(points[idx[pos - 1]], points[k]))
        if pos < len(idx) - 1:
            tramos.append(_dist(points[k], points[idx[pos + 1]]))
        blends[k] = round(min(blend_max, FACTOR_BLEND * min(tramos)) if tramos else 0.0, 2)
    return blends


def _particionar_si_larga(points: list, joints: list, pinzas: list, con_pinza: bool) -> list[int]:
    """
    Salvaguarda equivalente a fr5_trajectory_manager.particionar_trayectoria_larga por si MoveL.py
    se invoca directamente: si hay > 200 puntos y todos tienen delay == 0, divide en 4 partes.
    """
    n = len(points)
    if n <= UMBRAL_TRAYECTORIA_LARGA or any(p[7] > 0.0 for p in points):
        return []
    cortes = [max(0, round(n * k / PARTICIONES_LARGA) - 1) for k in range(1, PARTICIONES_LARGA)]
    cortes.append(n - 1)
    if con_pinza:
        for idx_c in range(len(cortes) - 1):
            base = cortes[idx_c]
            lim_inf = (cortes[idx_c - 1] + 10) if idx_c > 0 else 10
            lim_sup = cortes[idx_c + 1] - 10
            lo = max(lim_inf, base - 12)
            hi = min(lim_sup, base + 12)
            candidatos = [
                j for j in range(lo, hi + 1)
                if _cambio_mandibulas(pinzas, j) or _pinza_con_robot_quieto(joints, pinzas, j)
            ]
            if candidatos:
                cortes[idx_c] = min(candidatos, key=lambda j: abs(j - base))
    for c in cortes:
        points[c][7] = max(points[c][7], DELAY_PARTICION_S)
    return sorted(set(cortes))


class CartesianPointSender(Node):
    def __init__(self, modo: str = "con_pinza", tol: float = 2.0, tol_pinza: float = 2.5,
                 gracia_delay: float = 5.0, blend_mm: float = BLEND_CONTINUO_MM,
                 en_vuelo_max: int = MAX_EN_VUELO, tol_colineal_mm: float = TOL_COLINEAL_MM,
                 particionar_largas: bool = False):
        super().__init__('cartesian_point_sender')
        self.modo = modo
        self.con_pinza = (modo == "con_pinza")
        self.tol = float(tol)
        self.tol_pinza = float(tol_pinza)
        self.gracia_delay = float(gracia_delay)
        self.blend_mm = max(0.0, float(blend_mm))
        self.en_vuelo_max = max(1, int(en_vuelo_max))
        self.tol_colineal_mm = max(0.0, float(tol_colineal_mm))
        self.particionar_largas = bool(particionar_largas)

        self.stop_motion = False        # STOP del usuario (StopMotion() en /api_command o SIGTERM)
        self.alarma = None              # alarma del controlador durante la ejecución
        self.error_armado = False
        self.ultimo_error_code = None
        self.t_error_code = 0.0
        self.current_joint_positions = None
        self.t_joints = 0.0
        self.current_pinza_positions = None
        self._ultima_pinza_pub = None
        self._ignorar_stop_hasta = 0.0
        self._ruta_estado = None

        self.client = self.create_client(ROSCmdInterface, '/FR_ROS_API_service')
        self.create_subscription(String, '/current_joint_position', self.current_joint_callback, 10)
        self.create_subscription(String, '/current_endowrist_position', self.current_pinza_callback, 10)
        self.create_subscription(String, '/robot_error_code', self.robot_error_callback, 10)
        self.create_subscription(String, '/api_command', self.api_command_callback, 10)
        self.pub_pinza_cmd = self.create_publisher(String, '/endowrist_command', 10)
        self.pub_estado = self.create_publisher(String, '/ik_status', 10)

    # ------------------------------------------------------------------ callbacks
    def current_joint_callback(self, msg):
        try:
            joints = [float(x.strip()) for x in msg.data.split(',')]
        except ValueError:
            return
        if len(joints) == 6 and all(math.isfinite(j) for j in joints):
            self.current_joint_positions = joints
            self.t_joints = time.monotonic()

    def current_pinza_callback(self, msg):
        try:
            vals = [float(x.strip()) for x in msg.data.split(',')]
        except ValueError:
            return
        if len(vals) >= 4 and all(math.isfinite(v) for v in vals[:4]):
            self.current_pinza_positions = vals[:4]

    def robot_error_callback(self, msg):
        dato = msg.data.strip()
        if not dato:
            return
        self.ultimo_error_code = dato
        self.t_error_code = time.monotonic()
        if dato == "0,0":
            self.error_armado = True
        elif self.error_armado and self.alarma is None:
            self.alarma = f"el controlador entró en alarma (maincode,subcode={dato})"

    def api_command_callback(self, msg):
        if msg.data.strip() == "StopMotion()" and not self.stop_motion:
            if time.monotonic() < self._ignorar_stop_hasta:
                return
            self.log("[STOP] StopMotion() recibido. Deteniendo la trayectoria cartesiana...", "warn")
            self.stop_motion = True

    # ------------------------------------------------------------------ utilidades
    def log(self, texto, nivel="info"):
        try:
            self.pub_estado.publish(String(data=texto))
        except Exception:
            pass
        if nivel == "error":
            self.get_logger().error(texto)
        elif nivel in ("warn", "warning"):
            self.get_logger().warning(texto)
        else:
            self.get_logger().info(texto)

    def _escribir_estado_archivo(self, texto: str) -> None:
        if not self._ruta_estado:
            return
        try:
            with open(self._ruta_estado, "w", encoding="utf-8") as f:
                f.write(texto.strip() + "\n")
        except OSError:
            pass

    def publicar_pinza(self, pz, forzar: bool = False) -> None:
        if not self.con_pinza or pz is None:
            return
        if not forzar and self._ultima_pinza_pub is not None and _max_abs_diff(pz, self._ultima_pinza_pub) <= 1e-3:
            return
        self._ultima_pinza_pub = list(pz[:4])
        try:
            self.pub_pinza_cmd.publish(String(data=f"{pz[0]:.4f},{pz[1]:.4f},{pz[2]:.4f},{pz[3]:.4f}"))
        except Exception as e:
            self.get_logger().error(f"Error publicando comando de pinza: {e}")

    def joints_actuales(self):
        if self.current_joint_positions is None or time.monotonic() - self.t_joints > EDAD_MAX_TELEMETRIA_S:
            return None
        return self.current_joint_positions

    def send_command(self, command):
        """Envía un comando al servicio. Devuelve la respuesta (str) o None si no hubo respuesta a tiempo."""
        try:
            req = ROSCmdInterface.Request()
            req.cmd_str = command
            future = self.client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=TIMEOUT_SERVICIO_S)
            if not future.done():
                future.cancel()
                self.get_logger().warning(f'Sin respuesta del servicio a tiempo para {command}')
                return None
            res = str(future.result().cmd_res).strip()
            self.get_logger().info(f'Respuesta del servicio ({command}): {res}')
            return res
        except Exception as e:
            self.get_logger().error(f'Error llamando al servicio con {command}: {e}')
            return None

    def esperar(self, segundos):
        """Espera procesando callbacks. False si hubo STOP o alarma."""
        t_fin = time.monotonic() + segundos
        while time.monotonic() < t_fin:
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.stop_motion or self.alarma:
                return False
        return True

    def preparar_controlador(self):
        self.send_command("DragTeachSwitch(0)")
        t_reset = time.monotonic()
        self.send_command("ResetAllError()")
        limite = time.monotonic() + ESPERA_RESET_S
        while time.monotonic() < limite:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.stop_motion:
                return False, "detenido por el usuario"
            if self.t_error_code > t_reset + 0.3 and self.ultimo_error_code == "0,0":
                self.error_armado = True
                return True, ""
        if self.t_error_code == 0.0:
            self.log("AVISO: sin lecturas en /robot_error_code; no se podrán detectar alarmas.", "warn")
            return True, ""
        if self.ultimo_error_code != "0,0":
            return False, f"el controlador sigue en alarma ({self.ultimo_error_code}) tras ResetAllError()"
        self.error_armado = True
        return True, ""

    # ------------------------------------------------------------------ control de flujo continuo (sin delay)
    def _avanzar_cola_y_pinza(self, en_vuelo: deque) -> None:
        """
        Actualiza el estado de la cola de puntos MoveL en vuelo (tramos sin delay) y publica la
        pinza de los puntos intermedios a medida que la telemetría muestra que el robot pasa por ellos.
        Nunca aborta ni bloquea por tolerancia de error.
        """
        if not en_vuelo:
            return
        now = time.monotonic()
        q_act = self.joints_actuales()

        # Sincronización continua de pinza (shaft/wrist) según el punto más cercano en vuelo
        if self.con_pinza and q_act is not None:
            idx_mejor = min(range(len(en_vuelo)), key=lambda i: _max_abs_diff(q_act, en_vuelo[i]["q"]))
            if en_vuelo[idx_mejor]["pz"] is not None:
                self.publicar_pinza(en_vuelo[idx_mejor]["pz"])

        while en_vuelo:
            primero = en_vuelo[0]
            primero.setdefault("t_cab", now)       # momento en que pasó a ser el tramo en ejecución
            el = now - primero["t_cab"]
            # Respaldo por tiempo (telemetría perdida o estimación de duración desfasada): generoso,
            # para no encolar de más en el controlador.
            tiempo_cumplido = el >= 3.0 * primero["dur"] + 1.0
            if q_act is None:
                if tiempo_cumplido:
                    if self.con_pinza and primero["pz"] is not None:
                        self.publicar_pinza(primero["pz"])
                    en_vuelo.popleft()
                    continue
                break

            # Pasó por el punto: está muy cerca de él, o ya alcanzó su máxima cercanía y se aleja
            # (con blend el robot corta la esquina y no toca el punto exacto).
            # Antes se liberaba a 4° del punto o al estar "más cerca del siguiente": con pasos de décimas
            # de grado, y en las reversas de la trayectoria, la cola se vaciaba antes de tiempo y el
            # controlador recibía ráfagas de MoveL (timeouts de 3 s y frenadas).
            dist_0 = _max_abs_diff(q_act, primero["q"])
            paso = primero["paso"]
            primero["dmin"] = min(primero.get("dmin", float("inf")), dist_0)
            cerca = dist_0 <= max(0.2, 0.25 * paso)
            se_aleja = (primero["dmin"] <= 0.6 * paso
                        and dist_0 >= primero["dmin"] + max(0.15, 0.1 * paso))

            if cerca or se_aleja or tiempo_cumplido:
                if self.con_pinza and primero["pz"] is not None:
                    self.publicar_pinza(primero["pz"])
                en_vuelo.popleft()
            else:
                break

    def _esperar_hueco_cola(self, en_vuelo: deque) -> str | None:
        """Espera hasta que queden menos de en_vuelo_max puntos MoveL pendientes en el controlador."""
        while len(en_vuelo) >= self.en_vuelo_max:
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.stop_motion:
                return "stop"
            if self.alarma:
                return "alarma"
            self._avanzar_cola_y_pinza(en_vuelo)
        return None

    def esperar_fin_movimiento(self, desired_joint, duracion_s: float,
                               en_vuelo: deque | None = None,
                               exigir_reposo: bool = False) -> tuple[str, float]:
        """
        Espera únicamente a que termine el movimiento físico de un tramo SIN DELAY (sin exigir ±2°).
        Solo interrumpe ante STOP ("stop") o alarma del controlador ("alarma").
        """
        hist_q = deque()
        t0 = time.monotonic()
        t_sin_datos = None
        q_ini = None
        movido = False
        err_r = float("nan")
        dur = max(0.0, float(duracion_s))
        espera_min = max(ESPERA_MIN_REPOSO_S, min(1.5, 0.7 * dur))
        # Tope de seguridad solo para no quedar colgado si la telemetría nunca se estabiliza; mientras
        # el robot se mueva NO se da el tramo por terminado (la duración es solo una estimación).
        tope_seguridad = max(30.0, 10.0 * dur + 10.0)

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.stop_motion:
                return "stop", err_r
            if self.alarma:
                return "alarma", err_r
            if en_vuelo:
                self._avanzar_cola_y_pinza(en_vuelo)
            now = time.monotonic()
            el = now - t0
            q = self.joints_actuales()
            if q is None:
                t_sin_datos = t_sin_datos or now
                if now - t_sin_datos >= 0.5 and el >= max(1.0, 1.5 * dur + 1.0):
                    self.get_logger().warning("Sin telemetría al cerrar un tramo sin delay; se continúa.")
                    return "ok", err_r
                continue
            t_sin_datos = None
            if q_ini is None:
                q_ini = list(q)
            if not movido and _max_abs_diff(q, q_ini) >= 0.3:
                movido = True
            err_r = _max_abs_diff(q, desired_joint)
            hist_q.append((now, list(q)))
            while hist_q and now - hist_q[0][0] > VENTANA_REPOSO_S:
                hist_q.popleft()
            robot_quieto = _en_reposo(list(hist_q))

            if err_r <= self.tol and (not exigir_reposo or robot_quieto):
                return "ok", err_r
            if el >= espera_min and (movido or el >= max(1.2, dur)) and robot_quieto:
                return "ok", err_r
            if el >= tope_seguridad:
                self.get_logger().warning(
                    f"Tramo sin delay: la telemetría sigue variando tras {el:.0f} s; se continúa.")
                return "ok", err_r
        return "stop", err_r

    def esperar_fin_pinza(self, desired_pinza, duracion_max_s: float = 2.0) -> str:
        """Espera breve para que las mandíbulas actúen en un corte sin delay, sin abortar por tolerancia."""
        hist_p = deque()
        t0 = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t0) < duracion_max_s:
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.stop_motion:
                return "stop"
            if self.alarma:
                return "alarma"
            now = time.monotonic()
            pz = self.current_pinza_positions
            if pz is None:
                if now - t0 >= 0.35:
                    return "ok"
            else:
                if _max_abs_diff(pz, desired_pinza) <= self.tol_pinza:
                    return "ok"
                hist_p.append((now, list(pz)))
                while hist_p and now - hist_p[0][0] > VENTANA_REPOSO_S:
                    hist_p.popleft()
                if (now - t0) >= 0.7 and _en_reposo(list(hist_p)):
                    return "ok"
        return "ok"

    def validar_paro_delay(self, desired_joint, desired_pinza, timeout_viaje_s: float,
                           etiqueta_punto: str = "",
                           en_vuelo: deque | None = None,
                           exigir_reposo: bool = True) -> tuple[str, float, float]:
        """
        Regla de validación EN EL PARO con delay (> 0):
          1) Espera a que el robot llegue físicamente al paro del punto con delay (en reposo tras
             iniciar el movimiento). Si en el paro cumple error <= tol (y pinza <= tol_pinza en
             con_pinza), devuelve ("ok", err_r, err_p).
          2) Si en el paro el error supera tol, espera hasta self.gracia_delay (5.0 s) comprobando
             si entra en tolerancia.
          3) Si tras esos 5.0 s sigue sin cumplir, devuelve el motivo de fallo para abortar.
        """
        check_pinza = bool(self.con_pinza and desired_pinza is not None)
        hist_q, hist_p = deque(), deque()
        t0 = time.monotonic()
        q_ini = None
        movido = False
        t_sin_datos = None
        err_r, err_p = float("nan"), 0.0
        aviso_pinza = False

        # --- Fase 1: viaje hasta alcanzar físicamente el paro del punto con delay ---
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.stop_motion:
                return "stop", err_r, err_p
            if self.alarma:
                return "alarma", err_r, err_p
            if en_vuelo:
                self._avanzar_cola_y_pinza(en_vuelo)
            now = time.monotonic()
            el = now - t0
            q = self.joints_actuales()
            if q is None:
                t_sin_datos = t_sin_datos or now
                if now - t_sin_datos >= 2.0:
                    break
                continue
            t_sin_datos = None
            if q_ini is None:
                q_ini = list(q)
            if not movido and _max_abs_diff(q, q_ini) >= 0.3:
                movido = True
            err_r = _max_abs_diff(q, desired_joint)

            pinza_ok = True
            if check_pinza:
                pz = self.current_pinza_positions
                if pz is None:
                    if el >= 1.5:
                        if not aviso_pinza:
                            aviso_pinza = True
                            self.log("AVISO: sin lectura de la pinza; se verifica solo el robot.", "warn")
                        check_pinza = False
                    else:
                        pinza_ok = False
                else:
                    err_p = _max_abs_diff(pz, desired_pinza)
                    pinza_ok = err_p <= self.tol_pinza
                    hist_p.append((now, list(pz)))
                    while hist_p and now - hist_p[0][0] > VENTANA_REPOSO_S:
                        hist_p.popleft()

            hist_q.append((now, list(q)))
            while hist_q and now - hist_q[0][0] > VENTANA_REPOSO_S:
                hist_q.popleft()
            robot_quieto = _en_reposo(list(hist_q))

            en_paro = (not exigir_reposo) or (el >= 0.50 and robot_quieto)
            if en_paro and err_r <= self.tol and pinza_ok:
                return "ok", err_r, err_p

            if el >= ESPERA_MIN_REPOSO_S and (movido or el >= 1.2):
                pinza_quieta = (not check_pinza) or pinza_ok or _en_reposo(list(hist_p))
                if robot_quieto and pinza_quieta:
                    break
            if el > timeout_viaje_s and (robot_quieto or el >= 3.0 * timeout_viaje_s):
                break

        if not rclpy.ok() or self.stop_motion:
            return "stop", err_r, err_p
        if self.alarma:
            return "alarma", err_r, err_p

        # --- Fase 2: ventana estricta de 5.0 s en el paro de delay ---
        det = "sin telemetría" if math.isnan(err_r) else f"error robot {err_r:.2f}°"
        if check_pinza and not math.isnan(err_r) and err_p > self.tol_pinza:
            det += f", pinza {err_p:.2f}°"
        pref = f"{etiqueta_punto}: " if etiqueta_punto else ""
        self.log(
            f"[VALIDACIÓN DELAY] {pref}{det} supera ±{self.tol:.1f}°; "
            f"esperando {self.gracia_delay:.1f} s para cumplir tolerancia...",
            "warn",
        )

        t_fin_gracia = time.monotonic() + self.gracia_delay
        while rclpy.ok() and time.monotonic() < t_fin_gracia:
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.stop_motion:
                return "stop", err_r, err_p
            if self.alarma:
                return "alarma", err_r, err_p
            q = self.joints_actuales()
            if q is not None:
                err_r = _max_abs_diff(q, desired_joint)
                pinza_ok = True
                if check_pinza:
                    pz = self.current_pinza_positions
                    if pz is None:
                        if not aviso_pinza:
                            aviso_pinza = True
                            self.log("AVISO: sin lectura de la pinza; se verifica solo el robot.", "warn")
                        check_pinza = False
                    else:
                        err_p = _max_abs_diff(pz, desired_pinza)
                        pinza_ok = err_p <= self.tol_pinza
                if err_r <= self.tol and pinza_ok:
                    return "ok", err_r, err_p

        if self.stop_motion:
            return "stop", err_r, err_p
        if self.alarma:
            return "alarma", err_r, err_p
        if math.isnan(err_r):
            return "sin_telemetria", err_r, err_p
        if err_r > self.tol:
            return "fuera_tolerancia_robot", err_r, err_p
        return "fuera_tolerancia_pinza", err_r, err_p

    # ------------------------------------------------------------------ lectura de archivos
    @staticmethod
    def _leer_csv(ruta, columnas):
        filas = []
        with open(ruta, newline='') as f:
            for row in csv.reader(f, delimiter=','):
                if len(row) < columnas:
                    continue
                filas.append([float(v) for v in row])
        return filas

    # ------------------------------------------------------------------ ejecución
    def run(self) -> int:
        repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
        base_dir = os.environ.get('AN5_WORKSPACE_DIR', repo_root)
        self._ruta_estado = os.path.join(base_dir, 'movel_status.txt')
        try:
            points = self._leer_csv(os.path.join(base_dir, 'python_position.txt'), 8)
            joints = self._leer_csv(os.path.join(base_dir, 'joint_python_position.txt'), 6)
            ruta_pinza = os.path.join(base_dir, 'endowrist_python_position.txt')
            pinzas = self._leer_csv(ruta_pinza, 4) if os.path.exists(ruta_pinza) else []
        except (OSError, ValueError) as e:
            motivo = f"no se pudieron leer los archivos de la trayectoria cartesiana: {e}"
            self._escribir_estado_archivo(motivo)
            self.log(f"ERROR: {motivo}", "error")
            return EXIT_NO_INICIADO
        if not points or len(points) != len(joints):
            motivo = "archivos de trayectoria cartesiana vacíos o inconsistentes"
            self._escribir_estado_archivo(motivo)
            self.log(f"ERROR: {motivo}.", "error")
            return EXIT_NO_INICIADO

        pinzas = [p[:4] for p in pinzas] + [[0.0, 0.0, 0.0, 0.0]] * max(0, len(points) - len(pinzas))
        joints = [j[:6] for j in joints]
        cortes_auto = (_particionar_si_larga(points, joints, pinzas, self.con_pinza)
                       if self.particionar_largas else [])
        n = len(points)

        t_lim = time.monotonic() + ESPERA_SERVICIO_S
        while not self.client.wait_for_service(timeout_sec=1.0):
            if self.stop_motion or time.monotonic() > t_lim:
                motivo = "el servicio /FR_ROS_API_service no está disponible"
                self._escribir_estado_archivo(motivo)
                self.log(f"ERROR: {motivo}.", "error")
                return EXIT_STOP if self.stop_motion else EXIT_NO_INICIADO
            self.get_logger().info('Esperando al servicio /FR_ROS_API_service...')

        ok, motivo = self.preparar_controlador()
        if not ok:
            if self.stop_motion:
                return EXIT_STOP
            self._escribir_estado_archivo(motivo)
            self.log(f"ERROR: trayectoria cartesiana no iniciada: {motivo}.", "error")
            return EXIT_NO_INICIADO

        if cortes_auto:
            pts_txt = ", ".join(str(c + 1) for c in cortes_auto)
            self.log(
                f"[PARTICIÓN 4 PARTES] Trayectoria cartesiana larga sin delay ({n} > "
                f"{UMBRAL_TRAYECTORIA_LARGA} puntos): cortes en [{pts_txt}] con delay {DELAY_PARTICION_S:.2f} s."
            )

        num_delays = sum(1 for p in points if p[7] > 0.0)
        if num_delays == 0:
            desc_modo = f"SIN DELAY (MoveL continuo blend={self.blend_mm:.0f} mm, sin verificar ±2°)"
        elif num_delays == n:
            desc_modo = f"CON DELAY (comprueba ±{self.tol:.1f}° en cada paro, espera {self.gracia_delay:.0f} s o abortar)"
        else:
            desc_modo = (f"COMBINADO / PARTICIONADO ({num_delays} paro(s) validan ±{self.tol:.1f}° con "
                         f"{self.gracia_delay:.0f} s; tramos sin delay corren libres)")
        self.log(f"[CARTESIANO] Ejecutando {n} puntos con MoveL | {desc_modo} | modo {self.modo}.")

        es_parada = []
        for k in range(n):
            quieto_sig = k < n - 1 and _max_abs_diff(joints[k + 1], joints[k]) <= DQ_ROBOT_QUIETO
            corte_pz = self.con_pinza and (
                _cambio_mandibulas(pinzas, k) or _pinza_con_robot_quieto(joints, pinzas, k)
            )
            es_parada.append(k == n - 1 or points[k][7] > 0.0 or quieto_sig or corte_pz)

        # Anti micro saltos en tramos sin delay: puntos sobre la recta sin MoveL propio + blend adaptativo
        enviar = _puntos_a_enviar(points, pinzas, es_parada, self.con_pinza, self.tol_colineal_mm)
        blends = _blend_adaptativo(points, enviar, es_parada, self.blend_mm)
        n_mov = sum(enviar)
        libres = [blends[k] for k in range(n) if enviar[k] and not es_parada[k]]
        if libres:
            self.log(f"[CARTESIANO] {n} puntos -> {n_mov} MoveL (puntos sobre la recta ±{self.tol_colineal_mm:.2f} mm "
                     f"sin MoveL propio); blendR adaptativo {min(libres):.1f}-{max(libres):.1f} mm "
                     f"(máx {self.blend_mm:.0f} mm), hasta {self.en_vuelo_max} MoveL en cola.")

        slot_seq = 0
        q_ref = self.joints_actuales()
        movimiento_enviado = False
        fallos_servicio_consec = 0
        en_vuelo: deque = deque()
        dur_tramo_acum = 0.0
        ultimo_err_final = float("nan")

        for k in range(n):
            rclpy.spin_once(self, timeout_sec=0.0)
            if self.stop_motion:
                return self._fin(EXIT_STOP, k + 1, n, movimiento_enviado)
            if self.alarma:
                return self._fin(EXIT_ABORTADO, k + 1, n, movimiento_enviado, self.alarma)

            p = points[k]
            q = joints[k]
            pz = pinzas[k]
            vel = max(1.0, min(100.0, p[6]))
            delay_k = float(p[7])
            validar_k = delay_k > 0.0
            parada_k = es_parada[k]
            if not parada_k and not enviar[k]:
                continue   # punto sobre la recta del siguiente MoveL: la trayectoria es la misma
            es_cambio_pz = self.con_pinza and (
                _cambio_mandibulas(pinzas, k) or _pinza_con_robot_quieto(joints, pinzas, k)
            )

            # Control de flujo en tramos continuos para no saturar la cola interna de MoveL del FR5
            corte_cola = self._esperar_hueco_cola(en_vuelo)
            if corte_cola == "stop":
                return self._fin(EXIT_STOP, k + 1, n, movimiento_enviado)
            if corte_cola == "alarma":
                return self._fin(EXIT_ABORTADO, k + 1, n, movimiento_enviado, self.alarma)

            q_prev_paso = q_ref if q_ref is not None else (joints[k - 1] if k > 0 else q)
            paso_deg = _max_abs_diff(q, q_prev_paso)
            dur_paso = paso_deg / (VEL_MAX_JUNTA_DEG_S * vel / 100.0)
            umbral = (DQ_ROBOT_QUIETO if parada_k else DQ_MIN_MOVIMIENTO) if k > 0 else 0.25

            if q_ref is None or paso_deg >= umbral:
                slot = (slot_seq % 5) + 1
                slot_seq += 1
                blend_k = 0.0 if parada_k else blends[k]
                res_jnt = self.send_command(
                    f"JNTPoint({slot},{q[0]:.4f},{q[1]:.4f},{q[2]:.4f},"
                    f"{q[3]:.4f},{q[4]:.4f},{q[5]:.4f})"
                )
                cmd_movel = f"MoveL(JNT{slot},{vel:.2f},{blend_k:.2f})"
                res = self.send_command(cmd_movel)
                movimiento_enviado = True
                q_ref = q

                if res_jnt is None or res is None:
                    fallos_servicio_consec += 1
                    if fallos_servicio_consec >= 2:
                        return self._fin(
                            EXIT_ABORTADO, k + 1, n, movimiento_enviado,
                            "sin respuesta del servicio /FR_ROS_API_service al enviar MoveL",
                        )
                else:
                    fallos_servicio_consec = 0

                if self.stop_motion:
                    return self._fin(EXIT_STOP, k + 1, n, movimiento_enviado)
                if self.alarma:
                    return self._fin(EXIT_ABORTADO, k + 1, n, movimiento_enviado, self.alarma)

                if res == "-1":
                    # Rechazo explícito del controlador: dar margen breve para leer el código de alarma
                    self.esperar(0.55)
                    motivo_rechazo = self.alarma or f"{cmd_movel} fue rechazado por el controlador (código -1)"
                    return self._fin(EXIT_ABORTADO, k + 1, n, movimiento_enviado, motivo_rechazo)
                if res == "0":
                    self.get_logger().warning(
                        f"MoveL del punto {k + 1}/{n} devolvió código 0 sin alarma activa; "
                        "se continúa supervisando."
                    )

                dur_tramo_acum += dur_paso
                if not parada_k:
                    en_vuelo.append({
                        "k": k,
                        "q": q,
                        "pz": pz if (self.con_pinza and not es_cambio_pz) else None,
                        "paso": max(paso_deg, 0.5),
                        "dur": dur_paso,
                        "t": time.monotonic(),
                    })
                    if self.con_pinza and len(en_vuelo) == 1 and not es_cambio_pz:
                        self.publicar_pinza(pz)
                    continue

            if not parada_k:
                # Paso menor que DQ_MIN_MOVIMIENTO en un punto intermedio: no se envía y tampoco se
                # espera a que el robot se detenga (antes caía aquí abajo y frenaba: micro parada).
                continue

            # --- Punto de parada (delay > 0, cambio de pinza o punto final) ---
            dur_espera = max(dur_tramo_acum, dur_paso)
            timeout_viaje = max(TIMEOUT_MIN_S, FACTOR_TIMEOUT * dur_espera + 4.0)

            if validar_k:
                # Reglas 2, 3 y 4: comprobar error <= 2.0° en el paro; si no cumple, esperar 5 s o abortar
                estado, err_r, _ = self.validar_paro_delay(
                    q, None, timeout_viaje, etiqueta_punto=f"Punto {k + 1}/{n}", en_vuelo=en_vuelo
                )
                en_vuelo.clear()
                dur_tramo_acum = 0.0
                ultimo_err_final = err_r
                if estado == "stop":
                    return self._fin(EXIT_STOP, k + 1, n, movimiento_enviado)
                if estado != "ok":
                    motivo = self._formatear_motivo_validacion(estado, err_r, 0.0)
                    return self._fin(EXIT_ABORTADO, k + 1, n, movimiento_enviado, motivo)

                if self.con_pinza:
                    self.publicar_pinza(pz, forzar=True)
                    t_pz = 4.0 if es_cambio_pz else 0.8
                    est_pz, err_r, err_p = self.validar_paro_delay(
                        q, pz, t_pz, etiqueta_punto=f"Punto {k + 1}/{n} (pinza)", exigir_reposo=False
                    )
                    ultimo_err_final = err_r
                    if est_pz == "stop":
                        return self._fin(EXIT_STOP, k + 1, n, movimiento_enviado)
                    if est_pz != "ok":
                        motivo = self._formatear_motivo_validacion(est_pz, err_r, err_p)
                        return self._fin(EXIT_ABORTADO, k + 1, n, movimiento_enviado, motivo)
                    self.log(
                        f"[CARTESIANO] Punto {k + 1}/{n} validado en paro de delay "
                        f"(error robot {err_r:.2f}°, pinza {err_p:.2f}°)."
                    )
                else:
                    self.log(f"[CARTESIANO] Punto {k + 1}/{n} validado en paro de delay (error {err_r:.2f}°).")

                if not self.esperar(delay_k):
                    if self.stop_motion:
                        return self._fin(EXIT_STOP, k + 1, n, movimiento_enviado)
                    return self._fin(EXIT_ABORTADO, k + 1, n, movimiento_enviado, self.alarma or "alarma")
            else:
                # Reglas 1 y 3 (sin delay): solo esperar fin físico del movimiento, sin validar ±2°
                estado, err_r = self.esperar_fin_movimiento(
                    q, dur_espera, en_vuelo=en_vuelo, exigir_reposo=(k == n - 1)
                )
                en_vuelo.clear()
                if k < n - 1 and not (err_r <= 0.3):
                    # El vértice aún está terminando: sigue contando en la cola hasta que el robot
                    # llegue, para no tener más de en_vuelo_max MoveL pendientes en el controlador.
                    en_vuelo.append({"k": k, "q": q, "pz": None, "paso": max(paso_deg, 0.5),
                                     "dur": dur_paso, "t": time.monotonic()})
                dur_tramo_acum = 0.0
                ultimo_err_final = err_r
                if estado == "stop":
                    return self._fin(EXIT_STOP, k + 1, n, movimiento_enviado)
                if estado == "alarma":
                    return self._fin(EXIT_ABORTADO, k + 1, n, movimiento_enviado, self.alarma or "alarma")

                if self.con_pinza:
                    self.publicar_pinza(pz)
                    if es_cambio_pz:
                        est_pz = self.esperar_fin_pinza(pz, duracion_max_s=2.0)
                        if est_pz == "stop":
                            return self._fin(EXIT_STOP, k + 1, n, movimiento_enviado)
                        if est_pz == "alarma":
                            return self._fin(EXIT_ABORTADO, k + 1, n, movimiento_enviado, self.alarma or "alarma")

        resumen_ok = f"{n} puntos"
        if not math.isnan(ultimo_err_final):
            resumen_ok += f", error final {ultimo_err_final:.2f}°"
        self._escribir_estado_archivo(resumen_ok)
        self.log(f"[OK] Trayectoria cartesiana completada en el robot ({resumen_ok}).")
        return EXIT_OK

    def _formatear_motivo_validacion(self, estado: str, err_r: float, err_p: float) -> str:
        if estado == "alarma":
            return self.alarma or "alarma del controlador"
        if estado == "sin_telemetria":
            return f"sin telemetría del robot tras {self.gracia_delay:.0f} s de espera en paro de delay"
        if estado == "fuera_tolerancia_pinza":
            return (f"error de pinza {err_p:.2f}° supera ±{self.tol_pinza:.1f}° "
                    f"tras {self.gracia_delay:.0f} s de espera en paro de delay")
        return (f"error articular {err_r:.2f}° supera ±{self.tol:.1f}° "
                f"tras {self.gracia_delay:.0f} s de espera en paro de delay")

    def _fin(self, codigo, k, n, movimiento_enviado, motivo=""):
        if codigo == EXIT_STOP:
            self._escribir_estado_archivo("detenida por el usuario")
            self.log(f"[STOP] Trayectoria cartesiana detenida por el usuario en el punto {k}/{n}.", "warn")
            return codigo
        if movimiento_enviado:
            self._ignorar_stop_hasta = time.monotonic() + 1.5
            self.send_command("StopMotion()")   # vacía la cola del controlador
        detalle = f"punto {k}/{n}: {motivo}"
        self._escribir_estado_archivo(detalle)
        self.log(
            f"ERROR: Trayectoria cartesiana abortada en el {detalle}. Robot detenido. "
            "Revisa el estado en consola/controlador y presiona STOP (ResetAllError) antes de reenviar.",
            "error",
        )
        return codigo


def main(args=None):
    parser = argparse.ArgumentParser(description="Ejecutor de trayectorias cartesianas MoveL.")
    parser.add_argument("--modo", choices=("con_pinza", "sin_pinza"), default="con_pinza")
    parser.add_argument("--tol", type=float, default=2.0, help="error articular máximo en paros de delay (grados)")
    parser.add_argument("--tol-pinza", type=float, default=2.5, help="error máximo de la pinza en paros de delay (grados)")
    parser.add_argument("--gracia-delay", type=float, default=5.0, help="espera máxima (s) en paro de delay si supera --tol")
    parser.add_argument("--blend", type=float, default=BLEND_CONTINUO_MM, help="radio de suavizado MoveL máximo (mm) en puntos sin delay")
    parser.add_argument("--en-vuelo", type=int, default=MAX_EN_VUELO, help="MoveL pendientes en el controlador en tramos sin delay")
    parser.add_argument("--tol-colineal", type=float, default=TOL_COLINEAL_MM,
                        help="mm: puntos sobre la recta (dentro de esto) no generan MoveL propio; 0 = enviar todos")
    parser.add_argument("--particionar-largas", action="store_true",
                        help="regla 4 opcional: partir trayectorias > 200 puntos sin delay en 4 con validación")
    parsed_args, ros_args = parser.parse_known_args()

    codigo = EXIT_ABORTADO
    nodo = None
    try:
        rclpy.init(args=ros_args)
        nodo = CartesianPointSender(
            modo=parsed_args.modo,
            tol=parsed_args.tol,
            tol_pinza=parsed_args.tol_pinza,
            gracia_delay=parsed_args.gracia_delay,
            blend_mm=parsed_args.blend,
            en_vuelo_max=parsed_args.en_vuelo,
            tol_colineal_mm=parsed_args.tol_colineal,
            particionar_largas=parsed_args.particionar_largas,
        )

        def _sigterm(_signum, _frame):
            nodo.stop_motion = True   # el bucle de espera lo detecta en <= 10 ms
        signal.signal(signal.SIGTERM, _sigterm)

        codigo = nodo.run()
    except KeyboardInterrupt:
        codigo = EXIT_STOP
    except Exception as e:
        print(f"[MoveL.py] Error inesperado: {e}", file=sys.stderr)
        if nodo is not None:
            try:
                nodo._escribir_estado_archivo(f"error inesperado en MoveL.py: {e}")
                nodo._ignorar_stop_hasta = time.monotonic() + 1.5
                nodo.send_command("StopMotion()")
            except Exception:
                pass
        codigo = EXIT_ABORTADO
    finally:
        try:
            if nodo is not None:
                nodo.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    sys.exit(codigo)


if __name__ == '__main__':
    main()
