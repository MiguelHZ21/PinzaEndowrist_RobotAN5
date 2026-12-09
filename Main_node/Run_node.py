#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ***************************************************************
# Autores:    Miguel Hernandez (miguelhernandez@unicauca.edu.co)
#             Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
# ***************************************************************
"""
Run_node.py — Nodo ROS 2 principal de cinematica inversa y gestion de trayectorias
==================================================================================

Habla los topicos del sistema para el Robot AN5 (FR5) y la Pinza EndoWrist Xi:

  ENTRADA
    /current_joint_position     std_msgs/String   "j1,...,j6" en GRADOS
                                -> posicion REAL del robot; se usa como semilla y verificacion
    /current_endowrist_position std_msgs/String   "shaft,wrist,jaw_dx,jaw_sx" en GRADOS
                                -> posicion REAL de la pinza (servomotores)
    /input_cartesian_position   std_msgs/String   "x,y,z,rx,ry,rz" en mm y GRADOS

  SALIDA
    /output_joint_position      std_msgs/String   "j1,...,j6" en GRADOS, 17 decimales
    /endowrist_command          std_msgs/String   "shaft,wrist,jaw_dx,jaw_sx" en GRADOS
    /ik_status                  std_msgs/String   diagnostico legible de cada pedido

MODOS DE OPERACION (--modo con_pinza | sin_pinza)
-------------------------------------------------
  · con_pinza: además del robot, envía y sincroniza la pinza EndoWrist Xi.
  · sin_pinza: solo mueve el robot AN5.

EJECUCION DE TRAYECTORIAS (/input_cartesian_path, estado en /trajectory_state)
  1. SIN DELAY              : envío directo confiando en el controlador (Spline en articular, MoveL
                              continuo en cartesiano), sin verificar error ±2°; solo para ante fallo
                              real (alarma, rechazo -1 o STOP) informando el motivo en consola.
  2. CON DELAY              : en cada paro con delay se comprueba error <= 2° (y pinza <= 2.5°); si no
                              cumple, espera hasta 5 s y si sigue fuera de tolerancia detiene y aborta.
  3. COMBINADO              : tramos sin delay corren sin comprobar error; los paros con delay validan
                              <= 2° (5 s o abortar), y si siguen puntos sin delay corren sin comprobar.
  4. LARGAS SIN DELAY (>200): OPCIONAL (--particionar-largas, desactivada por defecto): 4 partes con
                              un micro-delay en cada corte para validar <= 2° (5 s o abortar).

USO
---
    # Con menu interactivo al iniciar para elegir con_pinza o sin_pinza:
    python3 Run_node.py

    # Especificando el modo directamente por linea de comandos:
    python3 Run_node.py --modo con_pinza
    python3 Run_node.py --modo sin_pinza
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time
import traceback
from collections import deque

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                           ReliabilityPolicy)
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from rclpy.callback_groups import ReentrantCallbackGroup
    from std_msgs.msg import String
except ImportError:  # pragma: no cover
    sys.exit("Falta ROS 2 (rclpy). Hacé:  source /opt/ros/humble/setup.bash")

from fr5_kinematics import (
    FR5,
    HOME_JOINTS_DEG,
    HOME_JOINTS_RAD,
    ParamsFR5,
    ik,
    ik_mejor,
    pose_a_T,
)
from fr5_trajectory_manager import (
    TOPICO_PINZA_COMANDO,
    TOPICO_PINZA_POSICION_REAL,
    GestorTrayectoria,
    seleccionar_modo_operacion,
)


# ---------------- Detección de reposo (llegada / robot detenido) ----------------
# Ventana (s) en la que la posición no debe cambiar más de UMBRAL_REPOSO_DEG para considerar reposo.
VENTANA_REPOSO_S = 0.6
UMBRAL_REPOSO_DEG = 0.1
# Tiempo mínimo (s) tras enviar el comando antes de evaluar reposo: da tiempo a que el
# movimiento arranque.
ESPERA_MIN_REPOSO_S = 1.0
# Si el robot no se ha movido nada, se considera "detenido lejos del punto" pasado este tiempo.
ESPERA_SIN_MOVIMIENTO_S = 5.0
# Telemetría más vieja que esto se considera perdida (no se evalúa reposo con datos congelados).
EDAD_MAX_TELEMETRIA_S = 1.0

# ---------------- Comunicación con el controlador ----------------
# Espera máxima del resultado de cada comando en /api_command_result. ROS_API.cpp espera la
# respuesta del controlador hasta 3 s, así que 4 s cubre el peor caso.
TIMEOUT_ACK_S = 4.0
# Pausa entre comandos cuando publisher_subscriber no publica resultados (versión antigua).
PAUSA_SIN_ACK_S = 0.03
# Tiempo máximo para ver el controlador sin alarma (0,0) después de ResetAllError().
ESPERA_RESET_S = 3.0
# Comandos de movimiento: un resultado FAIL con alarma activa en el controlador aborta.
COMANDOS_MOVIMIENTO = ("MoveJ", "MoveL", "SplinePTP", "SplineStart", "SplineEnd")


def _en_reposo(historial) -> bool:
    """True si la ventana (t, valores en grados) cubre VENTANA_REPOSO_S y nada se movió más de UMBRAL_REPOSO_DEG."""
    if len(historial) < 2 or historial[-1][0] - historial[0][0] < VENTANA_REPOSO_S * 0.8:
        return False
    muestras = np.array([v for _, v in historial])
    return bool(np.max(np.ptp(muestras, axis=0)) <= UMBRAL_REPOSO_DEG)


def _qos_comandos(profundidad: int = 10) -> QoSProfile:
    """
    Perfil QoS para canales de comando y estado en el nodo IK.
    Se usa DurabilityPolicy.VOLATILE para garantizar compatibilidad total en ROS 2
    tanto con publicadores VOLATILE (publisher_subscriber.py, rosbridge_websocket / Unity)
    como con publicadores TRANSIENT_LOCAL (simulador_completo.py).
    """
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=profundidad,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class NodoIK(Node):
    def __init__(self, args, modo_operacion: str = "con_pinza"):
        super().__init__("fr5_ik_node")
        self.params = ParamsFR5(d6=args.d6)
        self.salto_max = (None if args.salto_max is None
                          else math.radians(args.salto_max))
        self.modo_operacion = modo_operacion

        # Estado actual del robot (radianes) y de la pinza (grados)
        self.q_actual: np.ndarray | None = None
        self.edad_q = None
        self.pinza_actual_deg: np.ndarray | None = None
        self.edad_pinza = None

        # Historial y semilla encadenada para modo Cartesiano interactivo (Add / Remove / Reset)
        self.q_semilla_encadenada: np.ndarray | None = None
        self.historial_semillas: list[np.ndarray] = []

        # Instante (time.monotonic) de la última lectura válida del robot
        self.t_q: float = 0.0
        self.stop_requested: bool = False
        # Alarma del controlador detectada durante la ejecución (None = sin alarma). Es lo ÚNICO que
        # aborta una trayectoria articular; un "código 0" del driver por sí solo no lo hace.
        self.motion_failure: str | None = None
        self._first_joint_logged: bool = False
        self._first_pinza_logged: bool = False

        # Resultados de /api_command_result para el control de flujo (un comando en vuelo)
        self._resultados: deque = deque(maxlen=500)   # (t, ok, cmd, res, err)
        self._resultados_cv = threading.Condition()
        self._sin_ack = False        # True si publisher_subscriber no confirma comandos
        self._ack_fallidos = 0
        # Último código de error del controlador ("maincode,subcode") y cuándo llegó
        self.ultimo_error_code: str | None = None
        self.t_error_code: float = 0.0
        # Ventana en la que se ignora el StopMotion() que publica este mismo nodo al abortar
        self._ignorar_stop_hasta = 0.0
        # Hilo de ejecución de trayectoria / preview (uno a la vez)
        self._worker: threading.Thread | None = None
        self._lock_worker = threading.Lock()

        # Gestor de trayectorias (con_pinza / sin_pinza)
        self.gestor_trayectoria = GestorTrayectoria(self, modo=self.modo_operacion)

        cbg = ReentrantCallbackGroup()
        qos = _qos_comandos()

        # Publicadores
        self.pub_q = self.create_publisher(String, args.salida_topico, qos)
        self.pub_estado = self.create_publisher(String, "/ik_status", qos)
        self.pub_api = self.create_publisher(String, "/api_command", qos)
        self.pub_endowrist = self.create_publisher(String, TOPICO_PINZA_COMANDO, qos)
        self.pub_preview = self.create_publisher(String, "/preview_joint_position", qos)
        # Estado de cada archivo de trayectoria: "ESTADO|ruta|detalle"
        # ESTADO = RUNNING | DONE | ABORTED | REJECTED | STOPPED (lo usan los paneles de Unity)
        self.pub_traj_state = self.create_publisher(String, "/trajectory_state", qos)

        # Suscriptores de comandos y rutas TXT
        self.create_subscription(String, args.pose_topico, self.cb_pose, qos, callback_group=cbg)
        self.create_subscription(String, "/input_cartesian_path", self.cb_path, qos, callback_group=cbg)
        self.create_subscription(String, "/input_cartesian_path_preview", self.cb_path_preview, qos, callback_group=cbg)
        self.create_subscription(String, "/api_command", self.cb_api_command, qos, callback_group=cbg)
        self.create_subscription(String, "/api_command_result", self.cb_api_result, qos, callback_group=cbg)
        self.create_subscription(String, "/robot_error_code", self.cb_robot_error, qos, callback_group=cbg)
        self.error_armado = False   # se arma al ver el controlador limpio (0,0) tras iniciar la trayectoria

        # Suscriptor a la posición real de la pinza (/current_endowrist_position en GRADOS)
        self.create_subscription(
            String,
            args.pinza_topico,
            self.cb_pinza_string,
            qos,
            callback_group=cbg,
        )

        if args.joint_tipo == "string":
            self.create_subscription(String, args.joint_topico,
                                     self.cb_juntas_string, qos, callback_group=cbg)
        else:
            from sensor_msgs.msg import JointState
            self.create_subscription(JointState, args.joint_topico,
                                     self.cb_juntas_jointstate, qos, callback_group=cbg)

        self.get_logger().info(
            f"Nodo principal iniciado en modo '{self.modo_operacion.upper()}'. "
            f"Tópicos pinza: lectura='{args.pinza_topico}', comando='{TOPICO_PINZA_COMANDO}'."
        )

    # ---------------- escucha de STOP / restablecimiento en /api_command --
    def cb_api_command(self, msg: String) -> None:
        cmd = msg.data.strip()
        if cmd != "StopMotion()":
            return
        if time.monotonic() < self._ignorar_stop_hasta:
            return   # es el StopMotion() que este mismo nodo publicó al abortar
        self.stop_requested = True
        self.gestor_trayectoria.detener_ejecucion()
        self.q_semilla_encadenada = None
        self.historial_semillas.clear()
        with self._resultados_cv:
            self._resultados_cv.notify_all()   # despierta esperas de confirmación
        self._estado("[STOP] Parada recibida (StopMotion). Ejecución cancelada; nodo listo para nuevas órdenes.", "warn")

    @property
    def processing_commands(self) -> bool:
        """True mientras hay una trayectoria o un preview en ejecución."""
        return self._worker is not None and self._worker.is_alive()

    # ---------------- resultado de los comandos enviados al controlador ----
    def cb_api_result(self, msg: String) -> None:
        """
        Recibe "OK|cmd|res|" o "FAIL|cmd|res|maincode,subcode" desde publisher_subscriber.
        Se guarda para el control de flujo (enviar_comando). Un FAIL solo cuenta como fallo de
        la trayectoria si el controlador informa una alarma real (maincode,subcode distinto de 0,0):
        el "código 0" sin alarma suele ser el timeout de 3 s de ROS_API.cpp, no un rechazo.
        """
        partes = msg.data.split("|")
        if len(partes) < 3:
            return
        ok = partes[0] == "OK"
        cmd = partes[1]
        res = partes[2]
        err = partes[3].strip() if len(partes) > 3 else ""
        with self._resultados_cv:
            self._resultados.append((time.monotonic(), ok, cmd, res, err))
            self._resultados_cv.notify_all()
        if ok:
            return
        if (cmd.startswith(COMANDOS_MOVIMIENTO)
                and ((err and err != "0,0") or res == "-1")
                and self.processing_commands and not self.motion_failure):
            if err and err != "0,0":
                self.motion_failure = (f"{cmd} no fue aceptado: el controlador está en alarma "
                                       f"(maincode,subcode={err})")
            else:
                self.motion_failure = f"{cmd} fue rechazado por el controlador (código {res})"
        else:
            self.get_logger().warning(f"[API] {cmd} devolvió código {res} sin alarma del controlador "
                                      f"({err or 'sin código'}); se continúa supervisando.")

    def cb_robot_error(self, msg: String) -> None:
        """
        Alarma activa del controlador ("maincode,subcode") publicada por publisher_subscriber a 2 Hz.
        Solo cuenta después de haber visto el controlador limpio (0,0) desde que empezó la trayectoria,
        para no abortar por la alarma vieja que ResetAllError() aún no termina de borrar.
        """
        dato = msg.data.strip()
        if not dato:
            return
        self.ultimo_error_code = dato
        self.t_error_code = time.monotonic()
        if dato == "0,0":
            self.error_armado = True
            return
        if self.error_armado and self.processing_commands and not self.motion_failure:
            self.motion_failure = (f"el controlador entró en alarma durante el movimiento "
                                   f"(maincode,subcode={dato})")

    # ---------------- envío de comandos con control de flujo ----------------
    def enviar_comando(self, cmd: str, esperar: bool = True, timeout_s: float = TIMEOUT_ACK_S) -> str | None:
        """
        Publica `cmd` en /api_command. Con `esperar`, espera su resultado en /api_command_result
        antes de volver (un solo comando en vuelo: nunca se desbordan las colas de ROS).
        Devuelve "OK", "FAIL" o None (sin confirmación). Nunca lanza excepciones.
        """
        t0 = time.monotonic()
        try:
            self.pub_api.publish(String(data=cmd))
        except Exception as e:   # contexto ROS cerrándose
            self.get_logger().error(f"No se pudo publicar '{cmd}': {e}")
            return None
        if not esperar or self._sin_ack:
            time.sleep(PAUSA_SIN_ACK_S)
            return None
        with self._resultados_cv:
            while True:
                for i, r in enumerate(self._resultados):
                    if r[0] >= t0 and r[2] == cmd:
                        del self._resultados[i]
                        self._ack_fallidos = 0
                        return "OK" if r[1] else "FAIL"
                restante = timeout_s - (time.monotonic() - t0)
                if restante <= 0 or self.stop_requested:
                    break
                self._resultados_cv.wait(min(restante, 0.05))
        if not self.stop_requested:
            self._ack_fallidos += 1
            if self._ack_fallidos >= 2 and not self._sin_ack:
                self._sin_ack = True
                self._estado("AVISO: publisher_subscriber no confirma los comandos (/api_command_result); "
                             "se envían con pausas fijas.", "warn")
        return None

    def detener_robot(self, cerrar_spline: bool = False) -> None:
        """Detiene el robot (vacía la cola del controlador) sin que este nodo lo tome como STOP del usuario."""
        self._ignorar_stop_hasta = time.monotonic() + 1.5
        if cerrar_spline:
            self.enviar_comando("SplineEnd()", esperar=False)
        self.enviar_comando("StopMotion()", esperar=False)

    def preparar_controlador(self) -> tuple[bool, str]:
        """
        Sale del modo de enseñanza, borra errores y confirma que el controlador quedó sin alarma.
        Devuelve (ok, motivo). Sin telemetría de alarmas (/robot_error_code) se continúa con aviso.
        """
        self.enviar_comando("DragTeachSwitch(0)")
        t_reset = time.monotonic()
        self.enviar_comando("ResetAllError()")
        limite = time.monotonic() + ESPERA_RESET_S
        while time.monotonic() < limite:
            if self.stop_requested:
                return False, "detenido por el usuario"
            if self.t_error_code > t_reset + 0.3 and self.ultimo_error_code == "0,0":
                self.error_armado = True
                return True, ""
            time.sleep(0.02)
        if self.t_error_code == 0.0:
            self._estado("AVISO: sin lecturas en /robot_error_code; no se podrán detectar alarmas del "
                         "controlador durante la trayectoria.", "warn")
            return True, ""
        if self.ultimo_error_code != "0,0":
            return False, (f"el controlador sigue en alarma (maincode,subcode={self.ultimo_error_code}) "
                           "después de ResetAllError(); revísala en el controlador")
        self.error_armado = True
        return True, ""

    def q_actual_deg(self) -> np.ndarray | None:
        """Posición actual del robot en grados (None si no hay telemetría reciente)."""
        q = self.q_actual
        if q is None or time.monotonic() - self.t_q > EDAD_MAX_TELEMETRIA_S:
            return None
        return np.degrees(q)

    def esperar_llegada(self, objetivo_deg, tol_deg: float, timeout_s: float,
                        pinza_deg=None, tol_pinza_deg: float = 2.5,
                        extender_si_mueve: bool = True,
                        exigir_reposo: bool = False) -> tuple[str, float, float]:
        """
        Espera a que el robot (y la pinza si se pasa `pinza_deg`) llegue al objetivo.
        Devuelve (estado, error_robot_deg, error_pinza_deg) con estado:
          "ok"             error <= tolerancia (con `exigir_reposo`, además el robot ya quieto)
          "reposo"         el robot se detuvo (o nunca arrancó) fuera de tolerancia
          "timeout"        se agotó el tiempo (si `extender_si_mueve`, se prolonga mientras el robot
                           siga moviéndose, hasta 3 veces el tiempo)
          "alarma"         alarma del controlador
          "stop"           STOP del usuario
          "sin_telemetria" no hay lecturas del robot
        Nunca lanza excepciones ni bloquea más de 3 * timeout_s.
        """
        objetivo = np.asarray(objetivo_deg, dtype=float)
        p_obj = None if pinza_deg is None else np.asarray(pinza_deg[:4], dtype=float)
        hist_q: deque = deque()
        hist_p: deque = deque()
        t0 = time.monotonic()
        t_sin_datos = None
        q_ini = None
        movido = False
        err_r, err_p = float("nan"), 0.0
        ultimo_log = t0
        aviso_pinza = False
        while rclpy.ok():
            if self.stop_requested:
                return "stop", err_r, err_p
            if self.motion_failure:
                return "alarma", err_r, err_p
            now = time.monotonic()
            el = now - t0
            qd = self.q_actual_deg()
            if qd is None:
                t_sin_datos = t_sin_datos or now
                if now - t_sin_datos >= 3.0:
                    return "sin_telemetria", err_r, err_p
                time.sleep(0.02)
                continue
            t_sin_datos = None
            if q_ini is None:
                q_ini = qd.copy()
            if not movido and float(np.max(np.abs(qd - q_ini))) >= 0.3:
                movido = True
            err_r = float(np.max(np.abs(qd - objetivo)))

            pinza_ok = True
            if p_obj is not None:
                pz = self.pinza_actual_deg
                if pz is None:
                    if el >= 2.0:
                        if not aviso_pinza:
                            aviso_pinza = True
                            self._estado("AVISO: sin lectura de la pinza; se verifica solo el robot.", "warn")
                        p_obj = None
                    else:
                        pinza_ok = False
                else:
                    err_p = float(np.max(np.abs(pz - p_obj)))
                    pinza_ok = err_p <= tol_pinza_deg
                    hist_p.append((now, pz.copy()))
                    while hist_p and now - hist_p[0][0] > VENTANA_REPOSO_S:
                        hist_p.popleft()

            hist_q.append((now, qd))
            while hist_q and now - hist_q[0][0] > VENTANA_REPOSO_S:
                hist_q.popleft()
            robot_quieto = _en_reposo(list(hist_q))

            if err_r <= tol_deg and pinza_ok:
                if not exigir_reposo or robot_quieto:
                    return "ok", err_r, err_p
                if timeout_s > 0 and el > 3.0 * timeout_s:
                    return "ok", err_r, err_p   # dentro de tolerancia aunque con vibración residual
                time.sleep(0.01)
                continue

            if el >= ESPERA_MIN_REPOSO_S and (movido or el >= ESPERA_SIN_MOVIMIENTO_S):
                pinza_quieta = p_obj is None or pinza_ok or _en_reposo(list(hist_p))
                if (err_r <= tol_deg or robot_quieto) and pinza_quieta:
                    return "reposo", err_r, err_p

            if timeout_s > 0 and el > timeout_s:
                if not (extender_si_mueve and not robot_quieto and el < 3.0 * timeout_s):
                    return "timeout", err_r, err_p

            if now - ultimo_log >= 3.0:
                ultimo_log = now
                self.get_logger().info(f"[ESPERA {el:.0f}s] error máx robot {err_r:.2f}° "
                                       f"(tolerancia {tol_deg:.1f}°)")
            time.sleep(0.01)
        return "stop", err_r, err_p

    def esperar_fin_movimiento(self, objetivo_deg, duracion_s: float,
                               exigir_reposo: bool = False) -> tuple[str, float]:
        """
        Espera a que concluya físicamente un tramo SIN DELAY sin exigir ni validar tolerancia ±2°.
        Solo interrumpe ante STOP del usuario ("stop") o fallo/alarma del controlador ("alarma").
        """
        objetivo = np.asarray(objetivo_deg, dtype=float)
        hist_q: deque = deque()
        t0 = time.monotonic()
        t_sin_datos = None
        q_ini = None
        movido = False
        err_r = float("nan")
        dur = max(0.0, float(duracion_s))
        espera_min = max(ESPERA_MIN_REPOSO_S, min(1.5, 0.7 * dur))
        # Tope de seguridad solo para no quedar colgado si la telemetría nunca se estabiliza; mientras
        # el robot se mueva NO se da el tramo por terminado (la duración es solo una estimación:
        # supone vel% x 180°/s y el spline real del FR5 puede ser más lento).
        tope_seguridad = max(30.0, 10.0 * dur + 10.0)

        while rclpy.ok():
            if self.stop_requested:
                return "stop", err_r
            if self.motion_failure:
                return "alarma", err_r
            now = time.monotonic()
            el = now - t0
            qd = self.q_actual_deg()
            if qd is None:
                t_sin_datos = t_sin_datos or now
                if now - t_sin_datos >= 0.5 and el >= max(1.0, 1.5 * dur + 1.0):
                    self.get_logger().warning("Sin telemetría al cerrar un tramo sin delay; se continúa.")
                    return "ok", err_r
                time.sleep(0.02)
                continue
            t_sin_datos = None
            if q_ini is None:
                q_ini = qd.copy()
            if not movido and float(np.max(np.abs(qd - q_ini))) >= 0.3:
                movido = True
            err_r = float(np.max(np.abs(qd - objetivo)))
            hist_q.append((now, qd))
            while hist_q and now - hist_q[0][0] > VENTANA_REPOSO_S:
                hist_q.popleft()
            robot_quieto = _en_reposo(list(hist_q))

            if err_r <= 2.0 and (not exigir_reposo or robot_quieto):
                return "ok", err_r
            if el >= espera_min and (movido or el >= max(1.2, dur)) and robot_quieto:
                return "ok", err_r
            if el >= tope_seguridad:
                self.get_logger().warning(
                    f"Tramo sin delay: la telemetría sigue variando tras {el:.0f} s; se continúa.")
                return "ok", err_r
            time.sleep(0.01)
        return "stop", err_r

    def esperar_fin_pinza(self, pinza_deg, tol_pinza_deg: float = 2.5,
                          duracion_max_s: float = 2.0) -> str:
        """
        Espera breve para que las mandíbulas actúen en un corte sin delay, sin abortar por tolerancia.
        Solo devuelve "stop" o "alarma" si ocurre una parada o alarma real; en otro caso "ok".
        """
        p_obj = np.asarray(pinza_deg[:4], dtype=float)
        hist_p: deque = deque()
        t0 = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t0) < duracion_max_s:
            if self.stop_requested:
                return "stop"
            if self.motion_failure:
                return "alarma"
            now = time.monotonic()
            pz = self.pinza_actual_deg
            if pz is None:
                if now - t0 >= 0.35:
                    return "ok"
            else:
                if float(np.max(np.abs(pz - p_obj))) <= tol_pinza_deg:
                    return "ok"
                hist_p.append((now, pz.copy()))
                while hist_p and now - hist_p[0][0] > VENTANA_REPOSO_S:
                    hist_p.popleft()
                if (now - t0) >= 0.7 and _en_reposo(list(hist_p)):
                    return "ok"
            time.sleep(0.01)
        return "ok"

    def validar_paro_delay(self, objetivo_deg, tol_deg: float, timeout_viaje_s: float,
                           ventana_gracia_s: float = 5.0, pinza_deg=None,
                           tol_pinza_deg: float = 2.5, etiqueta_punto: str = "",
                           exigir_reposo: bool = True) -> tuple[str, float, float]:
        """
        Regla de validación EN EL PARO de delay (> 0):
          1) Espera a que el robot alcance físicamente el paro del punto con delay (en reposo tras
             iniciar el movimiento). Si en ese paro cumple error <= tol_deg (y pinza <= tol_pinza_deg),
             devuelve ("ok", err_r, err_p).
          2) Si en el paro el error supera tol_deg, espera hasta `ventana_gracia_s` (5.0 s)
             comprobando continuamente si entra en tolerancia.
          3) Si tras esos 5.0 s sigue sin cumplir, devuelve "fuera_tolerancia_robot",
             "fuera_tolerancia_pinza" o "sin_telemetria" para detener y abortar la trayectoria.
        """
        objetivo = np.asarray(objetivo_deg, dtype=float)
        p_obj = None if pinza_deg is None else np.asarray(pinza_deg[:4], dtype=float)
        hist_q: deque = deque()
        hist_p: deque = deque()
        t0 = time.monotonic()
        t_sin_datos = None
        q_ini = None
        movido = False
        err_r, err_p = float("nan"), 0.0
        aviso_pinza = False

        # --- Fase 1: desplazamiento hasta llegar físicamente al paro del punto con delay ---
        while rclpy.ok():
            if self.stop_requested:
                return "stop", err_r, err_p
            if self.motion_failure:
                return "alarma", err_r, err_p
            now = time.monotonic()
            el = now - t0
            qd = self.q_actual_deg()
            if qd is None:
                t_sin_datos = t_sin_datos or now
                if now - t_sin_datos >= 2.0:
                    break
                time.sleep(0.02)
                continue
            t_sin_datos = None
            if q_ini is None:
                q_ini = qd.copy()
            if not movido and float(np.max(np.abs(qd - q_ini))) >= 0.3:
                movido = True
            err_r = float(np.max(np.abs(qd - objetivo)))

            pinza_ok = True
            if p_obj is not None:
                pz = self.pinza_actual_deg
                if pz is None:
                    if el >= 1.5:
                        if not aviso_pinza:
                            aviso_pinza = True
                            self._estado("AVISO: sin lectura de la pinza; se verifica solo el robot.", "warn")
                        p_obj = None
                    else:
                        pinza_ok = False
                else:
                    err_p = float(np.max(np.abs(pz - p_obj)))
                    pinza_ok = err_p <= tol_pinza_deg
                    hist_p.append((now, pz.copy()))
                    while hist_p and now - hist_p[0][0] > VENTANA_REPOSO_S:
                        hist_p.popleft()

            hist_q.append((now, qd))
            while hist_q and now - hist_q[0][0] > VENTANA_REPOSO_S:
                hist_q.popleft()
            robot_quieto = _en_reposo(list(hist_q))

            # Solo se evalúa como "en el paro" cuando el robot ya se detuvo tras el margen de arranque
            en_paro = (not exigir_reposo) or (el >= 0.50 and robot_quieto)

            if en_paro and err_r <= tol_deg and pinza_ok:
                return "ok", err_r, err_p

            if el >= ESPERA_MIN_REPOSO_S and (movido or el >= 1.2):
                pinza_quieta = p_obj is None or pinza_ok or _en_reposo(list(hist_p))
                if robot_quieto and pinza_quieta:
                    break

            if timeout_viaje_s > 0 and el > timeout_viaje_s:
                if robot_quieto or el >= 3.0 * timeout_viaje_s:
                    break
            time.sleep(0.01)

        if not rclpy.ok() or self.stop_requested:
            return "stop", err_r, err_p
        if self.motion_failure:
            return "alarma", err_r, err_p

        # --- Fase 2: ventana estricta de 5.0 s en el paro de delay ---
        det = "sin telemetría" if math.isnan(err_r) else f"error robot {err_r:.2f}°"
        if p_obj is not None and not math.isnan(err_r) and err_p > tol_pinza_deg:
            det += f", pinza {err_p:.2f}°"
        pref = f"{etiqueta_punto}: " if etiqueta_punto else ""
        self._estado(
            f"[VALIDACIÓN DELAY] {pref}{det} supera ±{tol_deg:.1f}°; "
            f"esperando {ventana_gracia_s:.1f} s para cumplir tolerancia...",
            "warn",
        )

        t_fin_gracia = time.monotonic() + ventana_gracia_s
        while rclpy.ok() and time.monotonic() < t_fin_gracia:
            if self.stop_requested:
                return "stop", err_r, err_p
            if self.motion_failure:
                return "alarma", err_r, err_p
            qd = self.q_actual_deg()
            if qd is not None:
                err_r = float(np.max(np.abs(qd - objetivo)))
                pinza_ok = True
                if p_obj is not None:
                    pz = self.pinza_actual_deg
                    if pz is None:
                        if not aviso_pinza:
                            aviso_pinza = True
                            self._estado("AVISO: sin lectura de la pinza; se verifica solo el robot.", "warn")
                        p_obj = None
                    else:
                        err_p = float(np.max(np.abs(pz - p_obj)))
                        pinza_ok = err_p <= tol_pinza_deg
                if err_r <= tol_deg and pinza_ok:
                    return "ok", err_r, err_p
            time.sleep(0.01)

        if self.stop_requested:
            return "stop", err_r, err_p
        if self.motion_failure:
            return "alarma", err_r, err_p
        if math.isnan(err_r):
            return "sin_telemetria", err_r, err_p
        if err_r > tol_deg:
            return "fuera_tolerancia_robot", err_r, err_p
        return "fuera_tolerancia_pinza", err_r, err_p

    def publicar_estado_trayectoria(self, estado: str, archivo: str, detalle: str = "") -> None:
        try:
            self.pub_traj_state.publish(String(data=f"{estado}|{archivo}|{detalle}"))
        except Exception:
            pass

    # ---------------- posicion actual del robot real ----------------------
    def cb_juntas_string(self, msg: String) -> None:
        try:
            v = [float(x) for x in msg.data.split(",")]
        except ValueError:
            self.get_logger().warn(f"juntas ilegibles: {msg.data!r}")
            return
        if len(v) != 6 or not all(math.isfinite(x) for x in v):
            self.get_logger().warn(f"juntas invalidas: {msg.data!r}")
            return
        self.q_actual = np.radians(v)
        self.edad_q = self.get_clock().now()
        self.t_q = time.monotonic()
        if not self._first_joint_logged:
            self._first_joint_logged = True
            self.get_logger().info(
                f"[OK] Primera lectura de /current_joint_position recibida: {[round(x, 2) for x in v]}"
            )

    def cb_juntas_jointstate(self, msg) -> None:
        # Ordena por nombre j1..j6: no confies en el orden de llegada.
        try:
            idx = [list(msg.name).index(f"j{i}") for i in range(1, 7)]
        except ValueError:
            if len(msg.position) < 6:
                return
            idx = list(range(6))
        q = np.array([msg.position[i] for i in idx], dtype=float)
        if not np.all(np.isfinite(q)):
            return
        self.q_actual = q
        self.edad_q = self.get_clock().now()
        self.t_q = time.monotonic()

    # ---------------- posicion actual de la pinza real (servos) -----------
    def cb_pinza_string(self, msg: String) -> None:
        """
        Lee la posicion real de la pinza desde /current_endowrist_position
        en formato 'shaft,wrist,jaw_dx,jaw_sx' (en GRADOS).
        """
        try:
            v = [float(x.strip()) for x in msg.data.split(",")]
        except ValueError:
            self.get_logger().warn(f"Posicion de pinza ilegible: {msg.data!r}")
            return
        if len(v) < 4 or not all(math.isfinite(x) for x in v[:4]):
            self.get_logger().warn(f"Posicion de pinza invalida (esperaba 4 valores): {msg.data!r}")
            return
        self.pinza_actual_deg = np.array(v[:4], dtype=float)
        self.edad_pinza = self.get_clock().now()

    # ---------------- pedido de cinematica inversa ------------------------
    def _estado(self, texto: str, nivel: str = "info") -> None:
        self.pub_estado.publish(String(data=texto))
        if nivel == "error":
            self.get_logger().error(texto)
        elif nivel in ("warn", "warning"):
            self.get_logger().warning(texto)
        else:
            self.get_logger().info(texto)

    def cb_pose(self, msg: String) -> None:
        raw = msg.data.strip()

        # Comandos de control de semilla para sincronizar Remove / Reset con Unity
        if raw.upper().startswith("RESET_SEED"):
            parts = [x.strip() for x in raw.split(",")]
            if len(parts) == 7:
                try:
                    q_rst = [float(x) for x in parts[1:7]]
                    self.q_semilla_encadenada = np.radians(q_rst)
                except ValueError:
                    self.q_semilla_encadenada = self.q_actual.copy() if self.q_actual is not None else HOME_JOINTS_RAD.copy()
            else:
                self.q_semilla_encadenada = self.q_actual.copy() if self.q_actual is not None else HOME_JOINTS_RAD.copy()
            self.historial_semillas.clear()
            self._estado(
                f"Semilla IK reiniciada a {[round(float(x), 2) for x in np.degrees(self.q_semilla_encadenada)]}"
            )
            return

        if raw.upper() == "POP_SEED":
            if self.historial_semillas:
                self.historial_semillas.pop()
            if self.historial_semillas:
                self.q_semilla_encadenada = self.historial_semillas[-1].copy()
            else:
                self.q_semilla_encadenada = self.q_actual.copy() if self.q_actual is not None else HOME_JOINTS_RAD.copy()
            self._estado(
                f"Semilla IK revertida al punto anterior: {[round(float(x), 2) for x in np.degrees(self.q_semilla_encadenada)]}"
            )
            return

        try:
            v = [float(x) for x in raw.split(",")]
        except ValueError:
            self._estado(f"ERROR pose ilegible: {msg.data!r}", "error")
            self.pub_q.publish(String(data="NaN,NaN,NaN,NaN,NaN,NaN"))
            return
        if len(v) not in (6, 12) or not all(math.isfinite(x) for x in v):
            self._estado(f"ERROR pose invalida (esperaba 6 o 12 numeros finitos): "
                         f"{msg.data!r}", "error")
            self.pub_q.publish(String(data="NaN,NaN,NaN,NaN,NaN,NaN"))
            return

        x, y, z, rx, ry, rz = v[:6]
        T = pose_a_T(x / 1000.0, y / 1000.0, z / 1000.0,
                     math.radians(rx), math.radians(ry), math.radians(rz))

        if len(v) == 12:
            semilla = np.radians(v[6:12])
        elif self.q_semilla_encadenada is not None:
            semilla = self.q_semilla_encadenada
        elif self.q_actual is not None:
            semilla = self.q_actual
        else:
            semilla = HOME_JOINTS_RAD.copy()
            self._estado(
                f"AVISO: Posicion real no recibida. Usando postura Home {list(HOME_JOINTS_DEG)}",
                "warn",
            )

        sol = ik_mejor(T, q_semilla=semilla,
                       salto_max=self.salto_max,
                       params=self.params)

        if sol is None:
            todas = ik(T, q_semilla=semilla, params=self.params)
            if not todas:
                self._estado(
                    f"SIN SOLUCION: pose inalcanzable o fuera de limites "
                    f"articulares -> {msg.data}", "error")
            else:
                d = np.degrees(np.max(np.abs(todas[0].q - semilla)))
                self._estado(
                    f"RECHAZADA: hay {len(todas)} solucion(es) pero la mejor "
                    f"exige mover una junta {d:.1f} deg (limite "
                    f"{math.degrees(self.salto_max):.0f}) -> {msg.data}", "error")
            self.pub_q.publish(String(data="NaN,NaN,NaN,NaN,NaN,NaN"))
            return

        self.q_semilla_encadenada = sol.q.copy()
        self.historial_semillas.append(sol.q.copy())

        grados = sol.grados()
        self.pub_q.publish(String(data=",".join(f"{g:.17f}" for g in grados)))

        aviso = ""
        if sol.manipulabilidad < 0.01:
            aviso = f" | AVISO: Cerca de singularidad (sigma_min={sol.manipulabilidad:.4f})"
        if sol.singular:
            aviso += " | AVISO: Muñeca singular"

        q_str = f"J1:{grados[0]:.2f}, J2:{grados[1]:.2f}, J3:{grados[2]:.2f}, J4:{grados[3]:.2f}, J5:{grados[4]:.2f}, J6:{grados[5]:.2f}"
        self._estado(f"Cinemática calculada: {q_str}{aviso}")

    # ---------------- lectura y ejecucion de archivos TXT de trayectoria ------------------------
    def _lanzar_worker(self, objetivo, nombre: str) -> bool:
        """Arranca `objetivo` en el hilo de ejecución si no hay otro activo. Devuelve False si está ocupado."""
        with self._lock_worker:
            if self.processing_commands:
                return False
            self._worker = threading.Thread(target=objetivo, name=nombre, daemon=True)
            self._worker.start()
            return True

    def cb_path(self, msg: String) -> None:
        file_path = msg.data.strip()
        if self.processing_commands:
            self._estado("AVISO: Ya hay una trayectoria en ejecución. Presiona STOP primero si deseas cancelarla.", "warn")
            self.publicar_estado_trayectoria("REJECTED", file_path, "ya hay una trayectoria en ejecución")
            return
        if not os.path.isfile(file_path):
            self._estado(f"ERROR: Archivo no encontrado: {file_path}", "error")
            self.publicar_estado_trayectoria("REJECTED", file_path, "archivo no encontrado")
            return

        def _worker():
            estado, detalle = "ABORTED", "error interno"
            try:
                estado, detalle = self.gestor_trayectoria.procesar_archivo_trayectoria(file_path)
            except Exception as e:
                detalle = f"error interno: {e}"
                self._estado(f"ERROR procesando trayectoria {file_path}: {e}", "error")
                self.get_logger().error(traceback.format_exc())
                if self.gestor_trayectoria.movimiento_enviado:
                    try:
                        self.gestor_trayectoria.detener_ejecucion()
                        self.detener_robot(cerrar_spline=True)
                    except Exception:
                        pass
            finally:
                self.publicar_estado_trayectoria(estado, file_path, detalle)

        # Estado limpio para la nueva ejecución (antes de arrancar el hilo)
        self.stop_requested = False
        self.motion_failure = None
        self.error_armado = False
        self._sin_ack = False
        self._ack_fallidos = 0
        if not self._lanzar_worker(_worker, "trayectoria"):
            self.publicar_estado_trayectoria("REJECTED", file_path, "ya hay una trayectoria en ejecución")
            return
        self.publicar_estado_trayectoria("RUNNING", file_path, "")

    # ---------------- preview visual de trayectoria (solo Unity, NO robot fisico) ------
    def cb_path_preview(self, msg: String) -> None:
        file_path = msg.data.strip()
        if self.processing_commands:
            self._estado("AVISO: Ya hay una trayectoria o preview en ejecución. Presiona STOP para cancelar.", "warn")
            return
        if not os.path.isfile(file_path):
            self._estado(f"ERROR: Archivo no encontrado: {file_path}", "error")
            return

        def _worker_preview():
            try:
                self.gestor_trayectoria.reproducir_preview(file_path)
            except Exception as e:
                self._estado(f"ERROR en preview {file_path}: {e}", "error")
                self.get_logger().error(traceback.format_exc())

        self.stop_requested = False
        self._lanzar_worker(_worker_preview, "preview")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--modo", choices=("con_pinza", "sin_pinza"), default=None,
                    help="Modo de operacion: 'con_pinza' (verifica robot y pinza) "
                         "o 'sin_pinza' (verifica solo el robot). Si se omite, pregunta al iniciar.")
    ap.add_argument("--joint-topico", default="/current_joint_position")
    ap.add_argument("--joint-tipo", choices=("string", "jointstate"),
                    default="string",
                    help="string = std_msgs/String en grados (como MATLAB); "
                         "jointstate = sensor_msgs/JointState en radianes")
    ap.add_argument("--pinza-topico", default=TOPICO_PINZA_POSICION_REAL,
                    help=f"Topico de posicion real de la pinza en grados (def. {TOPICO_PINZA_POSICION_REAL})")
    ap.add_argument("--pose-topico", default="/input_cartesian_position")
    ap.add_argument("--salida-topico", default="/output_joint_position")
    ap.add_argument("--d6", type=float, default=FR5.d6,
                    help=f"offset del TCP sobre z6 en metros (def. {FR5.d6})")
    ap.add_argument("--salto-max", type=float, default=90.0,
                    help="rechaza soluciones que muevan una junta mas que esto "
                         "(grados). 0 o negativo = desactivar")
    ap.add_argument("--max-puntos-spline", type=int, default=0,
                    help="máximo de puntos por spline articular; 0 = sin límite (como el proyecto base). "
                         "Si el controlador rechaza splines largos, usar p. ej. 100")
    ap.add_argument("--particionar-largas", action="store_true",
                    help="regla 4 opcional: trayectorias > 200 puntos sin delay se parten en 4 con una "
                         "parada de validación ±2° en cada corte (desactivada por defecto)")
    args = ap.parse_args()
    if args.salto_max is not None and args.salto_max <= 0:
        args.salto_max = None

    modo_seleccionado = seleccionar_modo_operacion(args.modo)

    rclpy.init()
    nodo = NodoIK(args, modo_operacion=modo_seleccionado)
    nodo.gestor_trayectoria.max_puntos_spline = max(0, args.max_puntos_spline)
    nodo.gestor_trayectoria.particionar_largas = bool(args.particionar_largas)
    nodo.get_logger().info(
        "Política activa (Articular y Cartesiano): SIN DELAY = envío directo sin verificar ±2° "
        "(solo alarmas/fallos) | CON DELAY = comprobar <=2° en el paro (espera 5 s o abortar) | "
        "COMBINADO = valida en delays y libre sin delay | partición de largas (>200 pts): "
        + ("ACTIVADA" if args.particionar_largas else "desactivada"))
    executor = MultiThreadedExecutor()
    executor.add_node(nodo)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        nodo.stop_requested = True   # termina cualquier espera del hilo de trayectoria
        try:
            nodo.gestor_trayectoria.detener_ejecucion()
            executor.shutdown()
            nodo.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
