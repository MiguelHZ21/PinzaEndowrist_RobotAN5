#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ***************************************************************
# Autores:    Miguel Hernandez (miguelhernandez@unicauca.edu.co)
#             Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
# ***************************************************************
"""
fr5_trajectory_manager.py — Gestor de ejecucion de trayectorias (AN5 + EndoWrist Xi)
====================================================================================

Formatos de archivo (primera línea = encabezado, luego 8 o 12 columnas por fila):

  articular     J1,J2,J3,J4,J5,J6,speed,delay[,shaft,wrist,jaw_dx,jaw_sx]   (juntas en GRADOS)
                Se ejecutan las juntas tal cual (sin cinemática inversa). La pose se calcula con la
                cinemática directa solo para las validaciones de seguridad.
  cartesiano    X,Y,Z,Rx,Ry,Rz,speed,delay[,pinza x4]   (IK de Python + MoveL)

  Nota: hasta el 2026-11-29 "articular" llevaba X,Y,Z,Rx,Ry,Rz (formato del proyecto base). Esos
  archivos antiguos ahora se rechazan por límites articulares; hay que volver a exportarlos.

Políticas de ejecución unificadas (Articular y Cartesiano):

  1. SIN DELAY              : envío directo confiando en el controlador (SplineStart/SplinePTP/SplineEnd
                              en articular; MoveL continuo en cartesiano), sin verificar error ±2°.
                              Solo se detiene e informa en consola si ocurre un fallo real (alarma del
                              controlador, rechazo -1 o STOP del usuario).
  2. CON DELAY              : en el paro de cada punto con delay > 0 se comprueba error <= 2° (y pinza
                              <= 2.5° en con_pinza); si no cumple, espera 5 s y si sigue fuera aborta.
  3. COMBINADOS             : tramos sin delay corren sin comprobar error; cada paro con delay valida
                              <= 2° (5 s o abortar); si siguen puntos sin delay corren sin comprobación.
  4. LARGAS SIN DELAY (>200): OPCIONAL, desactivada por defecto (Run_node.py --particionar-largas):
                              divide en 4 partes con un pequeño delay en cada corte para validar
                              error <= 2° (5 s o abortar). Por defecto una trayectoria larga sin delay
                              se ejecuta como la Regla 1 (continua, sin paradas artificiales).

En ningún modo un "código 0" del driver aborta por sí solo: ROS_API.cpp lo devuelve también cuando
el controlador tarda más de 3 s en responder. Lo que aborta es una alarma real (GetRobotErrorCode)
o un rechazo explícito (-1).
"""

from __future__ import annotations

import math
import os
import shlex
import signal
import subprocess
import threading
import time
from typing import TYPE_CHECKING

import numpy as np
from std_msgs.msg import String

from fr5_kinematics import HOME_JOINTS_RAD, LIMITES, R_a_rpy, fk, ik_mejor, pose_a_T

if TYPE_CHECKING:
    from Run_node import NodoIK


# =============================================================================
# CONSTANTES
# =============================================================================
TOPICO_PINZA_POSICION_REAL = "/current_endowrist_position"
TOPICO_PINZA_COMANDO = "/endowrist_command"

ENCABEZADOS_VALIDOS = ("articular", "cartesiano")

TOL_LLEGADA_DEG = 2.0       # error máximo permitido en paros con delay (Articular y Cartesiano)
TOL_PINZA_DEG = 2.5         # error máximo de llegada de los servos de la pinza en paros con delay
ESPERA_GRACIA_DELAY_S = 5.0 # espera máxima (s) en paro de delay si el error inicial supera TOL_LLEGADA_DEG
UMBRAL_TRAYECTORIA_LARGA = 200  # más de estos puntos sin delay activa partición en 4 partes
PARTICIONES_LARGA = 4           # cantidad de partes para trayectorias largas sin delay
DELAY_PARTICION_S = 0.20        # pequeño delay (s) inyectado en cada corte de partición
DQ_MIN_MOVIMIENTO = 0.02    # paso articular mínimo (grados) para emitir un punto intermedio al driver
DQ_ROBOT_QUIETO = 1e-3      # por debajo de esto (grados) entre dos filas el robot está quieto en un vértice
DQ_APROXIMACION_DEG = 1.0   # si el robot está más lejos que esto del primer punto, se aproxima con MoveJ
DP_CAMBIO_PINZA = 0.5       # cambio de mandíbulas (grados) que obliga a sincronizar
VEL_MAX_JUNTA_DEG_S = 180.0 # velocidad articular máxima del FR5 (speed = % de esta)
TIMEOUT_MIN_S = 8.0         # tiempo prudente mínimo de desplazamiento a un punto con delay
FACTOR_TIMEOUT = 3.0        # tiempo prudente = FACTOR * duración estimada + 4 s
TIMEOUT_PINZA_S = 6.0       # espera máxima de los servos cuando actúan las mandíbulas

# Validaciones de seguridad del archivo
X_LIM = (-850.0, 850.0)
Y_LIM = (-850.0, 850.0)
Z_LIM = (-250.0, 850.0)
RX_LIM_1 = (-180.0, -20.0)
RX_LIM_2 = (20.0, 180.0)
MAX_SALTO_MM = 250.0
MAX_ORI_DEG = 45.0
MAX_JOINT_JUMP_DEG = 45.0


# Códigos de salida de MoveL.py
MOVEL_OK = 0
MOVEL_ABORTADO = 1
MOVEL_NO_INICIADO = 2
MOVEL_STOP = 3


# =============================================================================
# UTILIDADES
# =============================================================================
def duracion_estimada_s(qs_deg, vel_pct: float) -> float:
    """Duración aproximada (s) de recorrer los puntos `qs_deg` a `vel_pct` % de la velocidad articular."""
    v = VEL_MAX_JUNTA_DEG_S * max(float(vel_pct), 1.0) / 100.0
    total = 0.0
    for a, b in zip(qs_deg[:-1], qs_deg[1:]):
        if a is None or b is None:
            continue
        total += float(np.max(np.abs(np.asarray(b, dtype=float) - np.asarray(a, dtype=float))))
    return total / v


def timeout_prudente(duracion_s: float) -> float:
    return max(TIMEOUT_MIN_S, FACTOR_TIMEOUT * duracion_s + 4.0)


def cambio_mandibulas(valid_pinza, i: int) -> bool:
    """True si las mandíbulas cambian al llegar al punto i o al salir de él."""
    n = len(valid_pinza)
    jaw = lambda k: np.asarray(valid_pinza[k][2:4], dtype=float)
    antes = i > 0 and float(np.max(np.abs(jaw(i) - jaw(i - 1)))) > DP_CAMBIO_PINZA
    despues = i < n - 1 and float(np.max(np.abs(jaw(i + 1) - jaw(i)))) > DP_CAMBIO_PINZA
    return bool(antes or despues)


def pinza_con_robot_quieto(q_deg, valid_pinza, i: int) -> bool:
    """True si del punto i-1 al i solo se mueve la pinza (el robot no cambia de posición)."""
    if i == 0:
        return False
    dq = float(np.max(np.abs(np.asarray(q_deg[i], dtype=float) - np.asarray(q_deg[i - 1], dtype=float))))
    dp = float(np.max(np.abs(np.asarray(valid_pinza[i], dtype=float) - np.asarray(valid_pinza[i - 1], dtype=float))))
    return dq <= DQ_ROBOT_QUIETO and dp > DP_CAMBIO_PINZA


def marcar_puntos_sincronizacion(delays, valid_pinza, con_pinza: bool, q_deg=None) -> list[bool]:
    """
    Puntos donde se corta el spline y se espera al robot: último punto, puntos con delay > 0,
    puntos donde el robot permanece exactamente quieto entre dos filas consecutivas (dq <= DQ_ROBOT_QUIETO,
    como en los vértices de agarre/soltado) y, con pinza, apertura/cierre de mandíbulas y movimientos de la
    pinza con el robot quieto (la pinza debe actuar con el robot ya en el punto).
    """
    n = len(delays)
    sync = [i == n - 1 or delays[i] > 0 for i in range(n)]
    if q_deg is not None:
        for i in range(1, n):
            dq = float(np.max(np.abs(np.asarray(q_deg[i], dtype=float) - np.asarray(q_deg[i - 1], dtype=float))))
            if dq <= DQ_ROBOT_QUIETO:
                sync[i] = True
                sync[i - 1] = True
    if con_pinza:
        for i in range(n):
            if cambio_mandibulas(valid_pinza, i):
                sync[i] = True
            if q_deg is not None and pinza_con_robot_quieto(q_deg, valid_pinza, i):
                sync[i] = True
                sync[i - 1] = True
    return sync


def particionar_trayectoria_larga(
    valid_rows: list,
    valid_joints: list,
    valid_pinza: list,
    con_pinza: bool,
) -> tuple[list, list, list[int]]:
    """
    Regla 4: si la trayectoria no tiene delays (todos delay == 0) y supera UMBRAL_TRAYECTORIA_LARGA
    (> 200 puntos), la divide en PARTICIONES_LARGA (4) partes e inyecta DELAY_PARTICION_S en el
    final de cada parte para validar error <= 2° (con espera de 5 s o aborto) y sincronizar la pinza.
    Devuelve (valid_rows, valid_joints, indices_corte_base_0).
    """
    n = len(valid_rows)
    if n <= UMBRAL_TRAYECTORIA_LARGA or any(float(r[7]) > 0.0 for r in valid_rows):
        return valid_rows, valid_joints, []

    q_deg = [vj[0] for vj in valid_joints]
    cortes = [max(0, round(n * k / PARTICIONES_LARGA) - 1) for k in range(1, PARTICIONES_LARGA)]
    cortes.append(n - 1)

    # Si en modo con_pinza hay un vértice natural de pinza/mandíbula muy cerca de un corte interno,
    # alineamos el corte con ese vértice para evitar dos paradas seguidas.
    if con_pinza:
        for idx_c in range(len(cortes) - 1):
            base = cortes[idx_c]
            lim_inf = (cortes[idx_c - 1] + 10) if idx_c > 0 else 10
            lim_sup = cortes[idx_c + 1] - 10
            lo = max(lim_inf, base - 12)
            hi = min(lim_sup, base + 12)
            candidatos = [
                j for j in range(lo, hi + 1)
                if cambio_mandibulas(valid_pinza, j) or pinza_con_robot_quieto(q_deg, valid_pinza, j)
            ]
            if candidatos:
                cortes[idx_c] = min(candidatos, key=lambda j: abs(j - base))

    conjunto_cortes = set(cortes)
    nuevas_rows = []
    nuevos_joints = []
    for i, (r, vj) in enumerate(zip(valid_rows, valid_joints)):
        if i in conjunto_cortes:
            d = max(float(r[7]), DELAY_PARTICION_S)
            nuevas_rows.append((r[0], r[1], r[2], r[3], r[4], r[5], r[6], d))
            nuevos_joints.append((vj[0], vj[1], d))
        else:
            nuevas_rows.append(r)
            nuevos_joints.append(vj)
    return nuevas_rows, nuevos_joints, sorted(conjunto_cortes)


def seleccionar_modo_operacion(modo_arg: str | None) -> str:
    """
    Permite seleccionar el modo de operacion ('con_pinza' o 'sin_pinza')
    ya sea por argumento de linea de comandos o mediante menu interactivo.
    """
    if modo_arg in ("con_pinza", "sin_pinza"):
        return modo_arg

    print("\n" + "=" * 65)
    print("   SELECCIÓN DE MODO DE OPERACIÓN — ROBOT AN5 + ENDOWRIST XI")
    print("=" * 65)
    print("  [1] CON PINZA (Robot AN5 + Servos Pinza)")
    print("  [2] SIN PINZA (Solo Robot AN5)")
    print("=" * 65)

    while True:
        try:
            opcion = input("Seleccione modo [1/2] (Enter por defecto = 1 CON PINZA): ").strip().lower()
        except EOFError:
            return "con_pinza"

        if opcion in ("", "1", "con_pinza", "con"):
            return "con_pinza"
        if opcion in ("2", "sin_pinza", "sin"):
            return "sin_pinza"
        print("Opción no válida. Ingrese 1 (con_pinza) o 2 (sin_pinza).")


class _SeguidorPinza:
    """
    Durante un tramo spline (que se envía de una vez), publica la pinza de cada punto cuando el robot
    pasa por él, según la telemetría. Avanza solo hacia adelante y nunca lanza excepciones.
    """

    def __init__(self, gestor: "GestorTrayectoria", q_inicio, puntos_q, puntos_p) -> None:
        self.gestor = gestor
        self.q = [np.asarray(q_inicio, dtype=float)] + [np.asarray(x, dtype=float) for x in puntos_q]
        self.p = [None] + [list(x) for x in puntos_p]
        self._ev = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True, name="seguidor_pinza")

    def iniciar(self) -> "_SeguidorPinza":
        self._th.start()
        return self

    def detener(self) -> None:
        self._ev.set()
        self._th.join(timeout=1.0)

    def _run(self) -> None:
        k = 0
        while not self._ev.is_set():
            try:
                qd = self.gestor.nodo.q_actual_deg()
                if qd is not None and k < len(self.q) - 1:
                    hi = min(len(self.q) - 1, k + 6)
                    d = [float(np.max(np.abs(qd - self.q[i]))) for i in range(k, hi + 1)]
                    j = k + int(np.argmin(d))
                    if j > k:
                        k = j
                        if self.p[k] is not None:
                            self.gestor._publicar_pinza(self.p[k])
            except Exception as e:   # pragma: no cover - nunca debe tumbar la ejecución
                self.gestor.nodo.get_logger().debug(f"seguidor de pinza: {e}")
            self._ev.wait(0.02)


# =============================================================================
# GESTOR
# =============================================================================
class GestorTrayectoria:
    """
    Coordina la validacion y ejecucion de trayectorias (articulares, cartesianas
    y previews) en conjunto con el nodo principal `NodoIK`.
    """

    def __init__(self, nodo: "NodoIK", modo: str = "con_pinza") -> None:
        self.nodo = nodo
        self.modo = modo  # "con_pinza" o "sin_pinza"
        self.workspace_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
        self.proc_movel: subprocess.Popen | None = None
        self._lock_proc = threading.Lock()
        # Máximo de puntos por spline articular (0 = sin límite, como el proyecto base)
        self.max_puntos_spline = 0
        # Regla 4 (partición de trayectorias largas sin delay): opcional, desactivada por defecto
        self.particionar_largas = False
        # True en cuanto se envió algún movimiento al robot (para detenerlo ante un error interno)
        self.movimiento_enviado = False
        self._slot_seq = 0
        self._ultima_pinza = None
        self._lock_pinza = threading.Lock()
        self._motivo_rechazo = ""

    @property
    def con_pinza(self) -> bool:
        return self.modo == "con_pinza"

    def detener_ejecucion(self) -> None:
        """Detiene inmediatamente el subproceso MoveL.py (y sus hijos) si está activo."""
        with self._lock_proc:
            proc = self.proc_movel
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, signal.SIGTERM)   # start_new_session: el grupo es el del proceso
        except (ProcessLookupError, PermissionError, OSError):
            pass
        try:
            proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError, OSError):
                pass
        self.nodo._estado("[STOP] Subproceso MoveL.py detenido.", "warn")

    # -------------------------------------------------------------------------
    # 1. Validación y parseo de archivos de trayectoria
    # -------------------------------------------------------------------------
    def _rechazo(self, texto: str):
        self._motivo_rechazo = texto
        self.nodo._estado(texto, "error")
        return None

    def cargar_y_validar_txt(self, file_path: str, es_preview: bool = False):
        """
        Lee y valida un archivo TXT de trayectoria (articular = juntas en grados, o cartesiano).
        Devuelve (header, valid_rows, valid_joints, valid_pinza) o None si falla (motivo en
        self._motivo_rechazo). valid_rows = (x, y, z, rx, ry, rz, vel, delay) en mm/grados;
        valid_joints = (q_deg, vel, delay).
        """
        self._motivo_rechazo = ""
        try:
            with open(file_path, "r", encoding="utf-8", errors="replace") as f:
                lines = [ln.strip() for ln in f if ln.strip() and not ln.lstrip().startswith("#")]
        except OSError as e:
            return self._rechazo(f"ERROR: no se pudo leer {file_path}: {e}")

        if not lines:
            return self._rechazo(f"ERROR: archivo vacío: {file_path}")

        header = lines[0].lower()
        if header not in ENCABEZADOS_VALIDOS:
            return self._rechazo(
                f"ERROR: encabezado desconocido '{lines[0]}' en {os.path.basename(file_path)} "
                f"(válidos: {', '.join(ENCABEZADOS_VALIDOS)})")
        data_lines = lines[1:]
        if not data_lines:
            return self._rechazo(f"ERROR: {os.path.basename(file_path)} no tiene puntos.")
        es_q = header == "articular"   # filas con juntas J1..J6 en grados

        valid_rows, valid_joints, valid_pinza = [], [], []
        semilla_actual = (
            self.nodo.q_actual.copy() if self.nodo.q_actual is not None else HOME_JOINTS_RAD.copy()
        )
        prefijo = "preview " if es_preview else ""
        lim_deg = np.degrees(LIMITES)

        for idx, line in enumerate(data_lines, 1):
            parts = [x.strip() for x in line.split(",")]
            if len(parts) < 8:
                return self._rechazo(f"ERROR: fila {idx} inválida (menos de 8 columnas): {line}")
            try:
                v6 = [float(p) for p in parts[:6]]
                velocidad = float(parts[6])
                control = float(parts[7])
                pinza = [float(p) for p in parts[8:12]] if len(parts) >= 12 else [0.0, 0.0, 0.0, 0.0]
            except ValueError:
                return self._rechazo(f"ERROR: números ilegibles en la fila {idx}: {line}")
            if not all(math.isfinite(x) for x in v6 + pinza + [velocidad, control]):
                return self._rechazo(f"ERROR: valores no finitos en la fila {idx}: {line}")
            if not (0.0 < velocidad <= 100.0):
                return self._rechazo(f"ERROR: velocidad {velocidad} fuera de rango (1-100) en la fila {idx}")
            if control < 0.0:
                return self._rechazo(f"ERROR: delay negativo ({control}) en la fila {idx}")

            if es_q:
                q_deg = list(v6)
                for j in range(6):
                    if not (lim_deg[j, 0] - 1e-6 <= q_deg[j] <= lim_deg[j, 1] + 1e-6):
                        return self._rechazo(
                            f"ERROR: J{j + 1}={q_deg[j]:.2f}° fuera de los límites articulares "
                            f"[{lim_deg[j, 0]:.0f}, {lim_deg[j, 1]:.0f}] en la fila {idx}. El encabezado "
                            "'articular' exige juntas J1..J6 en grados; si el archivo tiene X,Y,Z,Rx,Ry,Rz "
                            "(formato antiguo), vuelve a exportarlo o usa el encabezado 'cartesiano'.")
                T = fk(np.radians(q_deg), self.nodo.params)
                x, y, z = (float(c) for c in T[:3, 3] * 1000.0)
                rx, ry, rz = (math.degrees(a) for a in R_a_rpy(T[:3, :3]))
            else:
                x, y, z, rx, ry, rz = v6

            if not (X_LIM[0] <= x <= X_LIM[1] and Y_LIM[0] <= y <= Y_LIM[1] and Z_LIM[0] <= z <= Z_LIM[1]):
                return self._rechazo(
                    f"ERROR: posición fuera de límites en la fila {idx}: X={x:.1f}, Y={y:.1f}, Z={z:.1f}")

            # Protección de muñeca [-180, -20] U [20, 180] (igual al proyecto base)
            if not ((RX_LIM_1[0] <= rx <= RX_LIM_1[1]) or (RX_LIM_2[0] <= rx <= RX_LIM_2[1])):
                return self._rechazo(
                    f"ERROR: orientación Rx={rx:.2f}° fuera de límites en la fila {idx} "
                    "(rango permitido: [-180, -20] o [20, 180])")

            if header == "cartesiano" and valid_rows:
                xp, yp, zp, rxp, ryp, rzp = valid_rows[-1][:6]
                dist_mm = math.sqrt((x - xp) ** 2 + (y - yp) ** 2 + (z - zp) ** 2)
                if dist_mm > MAX_SALTO_MM:
                    return self._rechazo(
                        f"BLOQUEO SEGURIDAD {prefijo}fila {idx}: salto XYZ de {dist_mm:.1f} mm "
                        f"supera el limite de {MAX_SALTO_MM} mm. Trayectoria rechazada.")
                max_ori_delta = max(abs((a - b + 180.0) % 360.0 - 180.0)
                                    for a, b in ((rx, rxp), (ry, ryp), (rz, rzp)))
                if max_ori_delta > MAX_ORI_DEG:
                    return self._rechazo(
                        f"BLOQUEO SEGURIDAD {prefijo}fila {idx}: variacion de orientacion de "
                        f"{max_ori_delta:.1f}° supera el limite de {MAX_ORI_DEG}°. Trayectoria rechazada.")

            if not es_q:
                T = pose_a_T(x / 1000.0, y / 1000.0, z / 1000.0,
                             math.radians(rx), math.radians(ry), math.radians(rz))
                sol = ik_mejor(T, q_semilla=semilla_actual, salto_max=self.nodo.salto_max,
                               params=self.nodo.params)
                if sol is None:
                    return self._rechazo(f"ERROR: sin solución IK para la fila {idx}: {x},{y},{z},{rx},{ry},{rz}")
                q_deg = sol.grados()
                semilla_actual = sol.q

            j4, j5 = q_deg[3], q_deg[4]
            if not es_preview and not (
                (0 <= j4 <= 90 and -90 <= j5 <= 90)
                or (-180 <= j4 <= 0)
                or (-267 <= j4 <= -180 and -90 <= j5 <= 90)
            ):
                return self._rechazo(f"ERROR: J4/J5 fuera de límites en la fila {idx}: J4={j4:.2f}, J5={j5:.2f}")

            if header != "cartesiano" and valid_joints:
                max_jump = float(np.max(np.abs(np.array(q_deg) - np.array(valid_joints[-1][0]))))
                if max_jump > MAX_JOINT_JUMP_DEG:
                    return self._rechazo(
                        f"BLOQUEO SEGURIDAD {prefijo}fila {idx}: salto articular de {max_jump:.1f}° "
                        f"supera el limite de {MAX_JOINT_JUMP_DEG}°. Trayectoria rechazada.")

            valid_rows.append((x, y, z, rx, ry, rz, velocidad, control))
            valid_joints.append((list(q_deg), velocidad, control))
            valid_pinza.append(pinza)

        return header, valid_rows, valid_joints, valid_pinza

    # -------------------------------------------------------------------------
    # 2. Ejecución en el robot físico
    # -------------------------------------------------------------------------
    def procesar_archivo_trayectoria(self, file_path: str) -> tuple[str, str]:
        """Valida y ejecuta un archivo. Devuelve (estado, detalle) para /trajectory_state."""
        self.movimiento_enviado = False
        resultado = self.cargar_y_validar_txt(file_path, es_preview=False)
        if resultado is None:
            return "REJECTED", self._motivo_rechazo or "el archivo no pasó la validación"

        # Se ejecutan TODOS los puntos del archivo (sin reducción): más puntos = trayectoria más fiel.
        header, valid_rows, valid_joints, valid_pinza = resultado
        cortes_larga = []
        if self.particionar_largas:
            valid_rows, valid_joints, cortes_larga = particionar_trayectoria_larga(
                valid_rows, valid_joints, valid_pinza, self.con_pinza
            )

        self.nodo._estado(
            f"[TRAYECTORIA] {os.path.basename(file_path)} validado ({len(valid_rows)} puntos) | "
            f"Tipo: {header.upper()} | Modo: {self.modo.upper()}"
        )
        if self.con_pinza:
            self._avisar_alcance_pinza(valid_pinza)
        if cortes_larga:
            pts_txt = ", ".join(str(c + 1) for c in cortes_larga)
            self.nodo._estado(
                f"[PARTICIÓN 4 PARTES] Trayectoria larga sin delay ({len(valid_rows)} > "
                f"{UMBRAL_TRAYECTORIA_LARGA} puntos): se adicionó delay de {DELAY_PARTICION_S:.2f} s "
                f"en los puntos [{pts_txt}] para validar error <= {TOL_LLEGADA_DEG:.1f}° y sincronizar pinza."
            )

        if header == "cartesiano":
            return self._ejecutar_trayectoria_cartesiana(valid_rows, valid_joints, valid_pinza, cortes_larga)
        return self._ejecutar_trayectoria_articular(valid_rows, valid_joints, valid_pinza, cortes_larga)

    def _avisar_alcance_pinza(self, valid_pinza) -> None:
        """
        Avisa si alguna fila pide a la pinza una postura que los servos ST3215 no alcanzan (por el
        acoplamiento de la matriz M). El nodo de la pinza reduce en ese caso solo la apertura de las
        mandíbulas (shaft y wrist exactos), así que la trayectoria se ejecuta, pero con menos apertura.
        Convención (caracterización / robot / Unity): abierta = (+a, +a), cerrada = (0, 0); signos opuestos inclinan.
        """
        try:
            from ST3215_kinematics import ST3215Kinematics
        except Exception:
            return
        k = ST3215Kinematics()
        reducidas, sin_alcance, peor = [], [], (1.0, None)
        for i, pz in enumerate(valid_pinza):
            _, factor = k.limitar_alcanzable(*pz[:4])
            if factor < 1.0:
                (sin_alcance if factor <= 0.0 else reducidas).append(i + 1)
                if factor < peor[0]:
                    peor = (factor, i + 1)
        if reducidas:
            self.nodo._estado(
                f"AVISO PINZA: {len(reducidas)} fila(s) piden más apertura de la que los servos alcanzan "
                f"(primera: fila {reducidas[0]}; peor: fila {peor[1]}, apertura al {peor[0] * 100:.0f} %). "
                "La pinza real abrirá menos en esas filas (shaft y wrist se conservan).", "warn")
        if sin_alcance:
            self.nodo._estado(
                f"AVISO PINZA: {len(sin_alcance)} fila(s) con shaft/wrist fuera del alcance de los servos aun "
                f"con la pinza cerrada (primera: fila {sin_alcance[0]}). En esas filas la pinza real no "
                "coincidirá con Unity.", "warn")

    # ---------------- utilidades de envío ----------------
    def _siguiente_slot(self) -> int:
        # Contador secuencial: siempre empieza en JNT1 (ROS_API.cpp rechaza índices mayores que la lista + 1)
        slot = (self._slot_seq % 5) + 1
        self._slot_seq += 1
        return slot

    @staticmethod
    def _cmd_jntpoint(slot: int, q) -> str:
        return (f"JNTPoint({slot},{q[0]:.4f},{q[1]:.4f},{q[2]:.4f},"
                f"{q[3]:.4f},{q[4]:.4f},{q[5]:.4f})")

    def _publicar_pinza(self, pz, forzar: bool = False) -> None:
        if not self.con_pinza or pz is None:
            return
        with self._lock_pinza:
            if (not forzar and self._ultima_pinza is not None
                    and max(abs(a - b) for a, b in zip(pz, self._ultima_pinza)) <= 1e-3):
                return
            self._ultima_pinza = list(pz)
        try:
            self.nodo.pub_endowrist.publish(
                String(data=f"{pz[0]:.4f},{pz[1]:.4f},{pz[2]:.4f},{pz[3]:.4f}"))
        except Exception as e:
            self.nodo.get_logger().error(f"No se pudo publicar la pinza: {e}")

    def _enviar_movej(self, q, vel: float) -> int:
        """JNTPoint + MoveJ con blend 0 (frena en el punto, no bloqueante). Devuelve nº de comandos sin OK."""
        self.movimiento_enviado = True
        slot = self._siguiente_slot()
        fallos = 0
        if self.nodo.enviar_comando(self._cmd_jntpoint(slot, q)) != "OK":
            fallos += 1
        if self.nodo.enviar_comando(f"MoveJ(JNT{slot},{vel:.2f},0.0)") != "OK":
            fallos += 1
        return fallos

    def _enviar_spline(self, idxs, q, vel) -> tuple[str | None, int]:
        """
        SplineStart + (JNTPoint + SplinePTP) por punto + SplineEnd, con control de flujo por
        confirmación. Devuelve (motivo_de_corte | None, nº de comandos sin OK). Corta solo por
        STOP del usuario ("stop") o alarma del controlador ("alarma").
        """
        self.movimiento_enviado = True
        fallos = 0
        if self.nodo.enviar_comando("SplineStart()") != "OK":
            fallos += 1
        for k in idxs:
            if self.nodo.stop_requested:
                return "stop", fallos
            if self.nodo.motion_failure:
                return "alarma", fallos
            slot = self._siguiente_slot()
            if self.nodo.enviar_comando(self._cmd_jntpoint(slot, q[k])) != "OK":
                fallos += 1
            cmd_ptp = f"SplinePTP(JNT{slot},{vel[k]:.2f})"
            res_ptp = self.nodo.enviar_comando(cmd_ptp)
            if self.nodo.stop_requested:
                return "stop", fallos
            if self.nodo.motion_failure:
                return "alarma", fallos
            if res_ptp == "FAIL":
                # ROS_API.cpp ya envió la trama al socket y esperó 3 s; damos margen al buffer sin duplicar el punto
                fallos += 1
                time.sleep(0.15)
            elif res_ptp != "OK":
                fallos += 1
        if self.nodo.enviar_comando("SplineEnd()") != "OK":
            fallos += 1
        if self.nodo.motion_failure:
            return "alarma", fallos
        return None, fallos

    # ---------------- terminaciones ----------------
    def _fin_stop(self, tipo: str) -> tuple[str, str]:
        self.nodo._estado(f"[STOP] Trayectoria {tipo} cancelada por el usuario.", "warn")
        return "STOPPED", "detenida por el usuario"

    def _abortar(self, tipo: str, k: int, n: int, motivo: str, cerrar_spline: bool) -> tuple[str, str]:
        self.nodo.detener_robot(cerrar_spline=cerrar_spline)
        self.nodo._estado(
            f"ERROR: Trayectoria {tipo} abortada en el punto {k}/{n}: {motivo}. "
            "Robot detenido. Revisa el estado en consola/controlador y presiona STOP (ResetAllError) antes de reenviar.",
            "error",
        )
        return "ABORTED", f"punto {k}/{n}: {motivo}"

    def _esperar_punto(self, k: int, n: int, objetivo_deg, duracion_s: float, validar: bool,
                       pinza_deg=None, exigir_reposo: bool = False,
                       ya_en_paro: bool = False) -> tuple[str, str] | None:
        """
        Gestiona el fin de tramo en el punto k (índice base 0):
          · Si `validar` es False (punto sin delay): solo espera a que termine el movimiento sin
            comprobar tolerancia ±2°; únicamente detiene ante STOP o alarma/fallo del controlador.
          · Si `validar` es True (punto con delay > 0 o corte de partición): comprueba en el paro
            si error <= 2° (y pinza <= 2.5° si aplica); si no cumple, espera 5 s y si sigue fuera
            detiene el robot y aborta la trayectoria.
        """
        self._k_alarma = k
        if not validar:
            estado, err_r = self.nodo.esperar_fin_movimiento(
                objetivo_deg, duracion_s, exigir_reposo=exigir_reposo
            )
            self._ultimo_error = err_r
            if estado == "stop":
                return self._fin_stop("articular")
            if estado == "alarma":
                return self._abortar("articular", self._punto_cercano(k) + 1, n,
                                     self.nodo.motion_failure or "alarma del controlador", cerrar_spline=False)
            return None

        estado, err_r, err_p = self.nodo.validar_paro_delay(
            objetivo_deg,
            TOL_LLEGADA_DEG,
            timeout_prudente(duracion_s),
            ventana_gracia_s=ESPERA_GRACIA_DELAY_S,
            pinza_deg=pinza_deg,
            tol_pinza_deg=TOL_PINZA_DEG,
            etiqueta_punto=f"Punto {k + 1}/{n}",
            exigir_reposo=not ya_en_paro,
        )
        self._ultimo_error = err_r
        if estado == "stop":
            return self._fin_stop("articular")
        if estado == "alarma":
            return self._abortar("articular", self._punto_cercano(k) + 1, n,
                                 self.nodo.motion_failure or "alarma del controlador", cerrar_spline=False)
        if estado == "ok":
            detalle = f"error robot {err_r:.2f}°" + (f", pinza {err_p:.2f}°" if pinza_deg is not None else "")
            self.nodo._estado(f"[ARTICULAR] Punto {k + 1}/{n} validado en paro de delay ({detalle}).")
            return None

        if estado == "sin_telemetria":
            motivo = (f"sin telemetría del robot tras {ESPERA_GRACIA_DELAY_S:.0f} s de espera "
                      f"para validar el paro de delay")
        elif estado == "fuera_tolerancia_pinza":
            motivo = (f"error de pinza {err_p:.2f}° supera ±{TOL_PINZA_DEG:.1f}° "
                      f"tras {ESPERA_GRACIA_DELAY_S:.0f} s de espera en paro de delay")
        else:
            motivo = (f"error articular {err_r:.2f}° supera ±{TOL_LLEGADA_DEG:.1f}° "
                      f"tras {ESPERA_GRACIA_DELAY_S:.0f} s de espera en paro de delay")
        return self._abortar("articular", k + 1, n, motivo, cerrar_spline=False)

    def _punto_cercano(self, k_defecto: int) -> int:
        """Índice del punto de la trayectoria más cercano al robot (para informar dónde ocurrió una alarma)."""
        qd = self.nodo.q_actual_deg()
        if qd is None or not getattr(self, "_q_tray", None):
            return k_defecto
        d = [float(np.max(np.abs(qd - qk))) for qk in self._q_tray]
        return int(np.argmin(d))

    def _pausa(self, segundos: float, k: int, n: int) -> tuple[str, str] | None:
        self.nodo._estado(f"[DELAY] Punto {k}/{n}: esperando {segundos:.2f} s...")
        t_fin = time.monotonic() + segundos
        while time.monotonic() < t_fin:
            if self.nodo.stop_requested:
                return self._fin_stop("articular")
            if self.nodo.motion_failure:
                return self._abortar("articular", k, n, self.nodo.motion_failure, cerrar_spline=False)
            time.sleep(0.02)
        return None

    # ---------------- ARTICULAR ----------------
    def _ejecutar_trayectoria_articular(self, valid_rows, valid_joints, valid_pinza,
                                        cortes_larga: list[int] | None = None) -> tuple[str, str]:
        nodo = self.nodo
        n = len(valid_joints)
        q = [np.asarray(vj[0], dtype=float) for vj in valid_joints]
        vel = [float(vj[1]) for vj in valid_joints]
        delay = [float(vj[2]) for vj in valid_joints]
        num_delays = sum(1 for d in delay if d > 0)
        sync = marcar_puntos_sincronizacion(delay, valid_pinza, self.con_pinza, q)
        if cortes_larga:
            politica = (f"LARGA SIN DELAY (> {UMBRAL_TRAYECTORIA_LARGA} pts): 4 particiones con "
                        f"validación ±{TOL_LLEGADA_DEG:.0f}° (espera {ESPERA_GRACIA_DELAY_S:.0f} s o abortar)")
        elif num_delays == 0:
            politica = "SIN DELAY: spline continuo sin verificar ±2° (solo alarmas/fallos)"
        elif num_delays == n:
            politica = (f"CON DELAY: comprueba ±{TOL_LLEGADA_DEG:.0f}° en cada paro "
                        f"(espera {ESPERA_GRACIA_DELAY_S:.0f} s o abortar)")
        else:
            politica = (f"COMBINADO: libre en tramos sin delay y valida ±{TOL_LLEGADA_DEG:.0f}° "
                        f"en {num_delays} paro(s) con delay ({ESPERA_GRACIA_DELAY_S:.0f} s o abortar)")
        nodo._estado(f"[ARTICULAR] Iniciando ejecución de {n} puntos | {politica} | "
                     f"tramos: {sum(sync[1:]) or 1} | modo: {self.modo}.")

        ok, motivo = nodo.preparar_controlador()
        if not ok:
            if nodo.stop_requested:
                return self._fin_stop("articular")
            nodo._estado(f"ERROR: Trayectoria articular no iniciada: {motivo}.", "error")
            return "REJECTED", motivo

        self._slot_seq = 0
        self._ultima_pinza = None
        self._q_tray = q
        self._ultimo_error = float("nan")
        fallos_cmd = 0

        # --- 1. Punto inicial: aproximación con MoveJ si el robot no está en él ---
        validar_p0 = delay[0] > 0.0
        q_act = nodo.q_actual_deg()
        if q_act is None or float(np.max(np.abs(q_act - q[0]))) > DQ_APROXIMACION_DEG:
            nodo._estado("[ARTICULAR] Aproximación al punto inicial (MoveJ)...")
            fallos_cmd += self._enviar_movej(q[0], vel[0])
            if self.con_pinza:
                self._publicar_pinza(valid_pinza[0], forzar=validar_p0)
            dur = duracion_estimada_s([q_act, q[0]], vel[0])
            fin = self._esperar_punto(
                0, n, q[0], dur, validar=validar_p0,
                pinza_deg=valid_pinza[0] if (self.con_pinza and validar_p0) else None,
            )
            if fin:
                return fin
        else:
            if self.con_pinza:
                self._publicar_pinza(valid_pinza[0], forzar=validar_p0)
            if validar_p0:
                fin = self._esperar_punto(
                    0, n, q[0], 0.5, validar=True,
                    pinza_deg=valid_pinza[0] if self.con_pinza else None,
                )
                if fin:
                    return fin

        if delay[0] > 0:
            fin = self._pausa(delay[0], 1, n)
            if fin:
                return fin

        # --- 2. Tramos spline entre puntos de sincronización ---
        q_ref = q[0]
        s = 1
        while s < n:
            e = s
            while not sync[e]:
                e += 1
            if self.max_puntos_spline > 0 and e - s + 1 > self.max_puntos_spline:
                e = s + self.max_puntos_spline - 1

            idxs = []
            for k in range(s, e + 1):
                umbral_k = DQ_ROBOT_QUIETO if k == e else DQ_MIN_MOVIMIENTO
                if float(np.max(np.abs(q[k] - q_ref))) >= umbral_k:
                    idxs.append(k)
                    q_ref = q[k]

            seguidor = None
            if self.con_pinza and len(idxs) > 1:
                intermedios = list(range(s, e))   # el último se publica al llegar (sincronización)
                seguidor = _SeguidorPinza(self, q[s - 1], [q[k] for k in intermedios],
                                          [valid_pinza[k] for k in intermedios]).iniciar()
            try:
                if len(idxs) == 1:
                    fallos_cmd += self._enviar_movej(q[idxs[0]], vel[idxs[0]])
                    if nodo.stop_requested:
                        return self._fin_stop("articular")
                    if nodo.motion_failure:
                        return self._abortar("articular", idxs[0] + 1, n,
                                             nodo.motion_failure, cerrar_spline=False)
                elif len(idxs) > 1:
                    corte, fallos = self._enviar_spline(idxs, q, vel)
                    fallos_cmd += fallos
                    if corte == "stop":
                        return self._fin_stop("articular")
                    if corte == "alarma":
                        return self._abortar("articular", self._punto_cercano(s) + 1, n,
                                             nodo.motion_failure or "alarma", cerrar_spline=True)

                # Reglas 1, 2, 3 y 4: solo se valida ±2° si este punto tiene delay > 0
                validar = delay[e] > 0.0
                dur = duracion_estimada_s(q[s - 1:e + 1], min(vel[s:e + 1]))
                fin = self._esperar_punto(e, n, q[e], dur, validar=validar,
                                          exigir_reposo=(e == n - 1))
                if fin:
                    return fin
            finally:
                if seguidor is not None:
                    seguidor.detener()

            # Pinza del punto de sincronización: actúa con el robot ya en el punto
            if self.con_pinza:
                self._publicar_pinza(valid_pinza[e], forzar=validar)
                es_cambio_pinza = cambio_mandibulas(valid_pinza, e) or pinza_con_robot_quieto(q, valid_pinza, e)
                if validar:
                    # El brazo ya está detenido y validado en el paro; ahora validamos la pinza sin repetir espera de reposo
                    fin_pz = self._esperar_punto(
                        e, n, q[e], TIMEOUT_PINZA_S if es_cambio_pinza else 0.6,
                        validar=True, pinza_deg=valid_pinza[e], ya_en_paro=True,
                    )
                    if fin_pz:
                        return fin_pz
                elif es_cambio_pinza:
                    est_pz = nodo.esperar_fin_pinza(valid_pinza[e], TOL_PINZA_DEG, duracion_max_s=2.0)
                    if est_pz == "stop":
                        return self._fin_stop("articular")
                    if est_pz == "alarma":
                        return self._abortar("articular", e + 1, n,
                                             nodo.motion_failure or "alarma", cerrar_spline=False)

            if delay[e] > 0:
                fin = self._pausa(delay[e], e + 1, n)
                if fin:
                    return fin
            s = e + 1

        if nodo.motion_failure:
            return self._abortar("articular", n, n, nodo.motion_failure, cerrar_spline=False)

        extras = []
        if cortes_larga:
            extras.append("4 particiones validadas")
        if fallos_cmd:
            extras.append(f"{fallos_cmd} comando(s) sin confirmación del driver")
        err_txt = "" if math.isnan(self._ultimo_error) else f"error final {self._ultimo_error:.2f}°"
        detalle = ", ".join([f"{n} puntos"] + ([err_txt] if err_txt else []) + extras)
        nodo._estado(f"[OK] Trayectoria articular completada ({detalle}; modo '{self.modo}').")
        return "DONE", detalle

    # ---------------- CARTESIANO ----------------
    def _ejecutar_trayectoria_cartesiana(self, valid_rows, valid_joints, valid_pinza,
                                         cortes_larga: list[int] | None = None) -> tuple[str, str]:
        nodo = self.nodo
        self.detener_ejecucion()
        ruta_estado_movel = os.path.join(self.workspace_root, "movel_status.txt")
        try:
            if os.path.exists(ruta_estado_movel):
                os.remove(ruta_estado_movel)
            with open(os.path.join(self.workspace_root, "python_position.txt"), "w", encoding="utf-8") as f:
                for r in valid_rows:
                    f.write(f"{r[0]},{r[1]},{r[2]},{r[3]},{r[4]},{r[5]},{r[6]},{r[7]}\n")
            with open(os.path.join(self.workspace_root, "joint_python_position.txt"), "w", encoding="utf-8") as f:
                for q_deg, vel, ctrl in valid_joints:
                    f.write(",".join(f"{g:.17f}" for g in q_deg) + f",{vel:.2f},{ctrl:.2f}\n")
            with open(os.path.join(self.workspace_root, "endowrist_python_position.txt"), "w", encoding="utf-8") as f:
                for pz in valid_pinza:
                    f.write(f"{pz[0]},{pz[1]},{pz[2]},{pz[3]}\n")
        except OSError as e:
            nodo._estado(f"ERROR: no se pudieron escribir los archivos para MoveL.py: {e}", "error")
            return "REJECTED", f"no se pudieron escribir los archivos intermedios: {e}"

        ros2_ws_dir = os.path.join(self.workspace_root, "ros2_ws")
        script_path = os.path.join(ros2_ws_dir, "src", "code", "code", "MoveL.py")
        setup_bash = os.path.join(ros2_ws_dir, "install", "setup.bash")
        for ruta in (script_path, setup_bash):
            if not os.path.isfile(ruta):
                nodo._estado(f"ERROR: no existe {ruta}", "error")
                return "REJECTED", f"no existe {ruta}"

        script = (
            f"export AN5_WORKSPACE_DIR={shlex.quote(self.workspace_root)}; "
            "source /opt/ros/humble/setup.bash && "
            f"source {shlex.quote(setup_bash)} && "
            f"exec python3 {shlex.quote(script_path)} --modo {self.modo} "
            f"--tol {TOL_LLEGADA_DEG} --tol-pinza {TOL_PINZA_DEG} "
            f"--gracia-delay {ESPERA_GRACIA_DELAY_S}"
            + (" --particionar-largas" if self.particionar_largas else "")
        )
        try:
            proc = subprocess.Popen(["bash", "-c", script], start_new_session=True)
        except OSError as e:
            nodo._estado(f"ERROR: no se pudo iniciar MoveL.py: {e}", "error")
            return "REJECTED", f"no se pudo iniciar MoveL.py: {e}"
        with self._lock_proc:
            self.proc_movel = proc
        self.movimiento_enviado = True

        num_delays = sum(1 for r in valid_rows if float(r[7]) > 0.0)
        if cortes_larga:
            resumen = "4 particiones con validación ±2°"
        elif num_delays == 0:
            resumen = "sin delay (envío continuo, solo alarmas/fallos)"
        elif num_delays == len(valid_rows):
            resumen = f"con delay (comprueba ±{TOL_LLEGADA_DEG:.0f}° en cada paro, 5 s o abortar)"
        else:
            resumen = f"combinado ({num_delays} paro(s) con validación ±{TOL_LLEGADA_DEG:.0f}°)"
        nodo._estado(f"[CARTESIANO] MoveL.py iniciado (PID {proc.pid}, {len(valid_rows)} puntos, "
                     f"{resumen}, modo: {self.modo}).")

        while proc.poll() is None:
            if nodo.stop_requested:
                self.detener_ejecucion()
                return self._fin_stop("cartesiana")
            time.sleep(0.05)
        rc = proc.returncode
        with self._lock_proc:
            self.proc_movel = None

        detalle_movel = ""
        try:
            if os.path.isfile(ruta_estado_movel):
                with open(ruta_estado_movel, "r", encoding="utf-8", errors="replace") as f:
                    detalle_movel = f.read().strip()
        except OSError:
            pass

        if rc == MOVEL_OK:
            det_ok = detalle_movel or f"{len(valid_rows)} puntos"
            nodo._estado(f"[OK] Trayectoria cartesiana completada ({det_ok}; modo '{self.modo}').")
            return "DONE", det_ok
        if rc == MOVEL_STOP or nodo.stop_requested:
            return self._fin_stop("cartesiana")
        if rc == MOVEL_NO_INICIADO:
            motivo_no_ini = detalle_movel or "MoveL.py no pudo iniciar (servicio o controlador no disponible)"
            nodo._estado(f"ERROR: MoveL.py no pudo iniciar la trayectoria cartesiana: {motivo_no_ini}.", "error")
            return "REJECTED", motivo_no_ini
        motivo_abort = detalle_movel or f"MoveL.py terminó con código {rc}"
        nodo._estado(f"ERROR: Trayectoria cartesiana abortada ({motivo_abort}).", "error")
        return "ABORTED", motivo_abort

    # -------------------------------------------------------------------------
    # 3. Reproducción de Preview Visual (solo Unity, NO mueve el robot físico)
    # -------------------------------------------------------------------------
    def reproducir_preview(self, file_path: str) -> None:
        """Reproduce visualmente la trayectoria en Unity sin enviar al robot fisico."""
        resultado = self.cargar_y_validar_txt(file_path, es_preview=True)
        if resultado is None:
            return

        _, valid_rows, valid_joints, valid_pinza = resultado
        self.nodo._estado(f"[PREVIEW] Reproduciendo {len(valid_joints)} puntos en Unity...")

        for (q_deg, _, control), pinza in zip(valid_joints, valid_pinza):
            if self.nodo.stop_requested:
                self.nodo._estado("[STOP] Preview detenido por el usuario.", "warn")
                return

            delay = max(control, 0.25)
            q_str = ",".join(f"{g:.4f}" for g in q_deg)
            pz_str = f"{pinza[0]:.4f},{pinza[1]:.4f},{pinza[2]:.4f},{pinza[3]:.4f}"
            self.nodo.pub_preview.publish(String(data=f"{q_str},{pz_str}"))

            t_fin = time.monotonic() + delay
            while time.monotonic() < t_fin and not self.nodo.stop_requested:
                time.sleep(0.05)

        self.nodo._estado(f"[OK] Preview completado ({len(valid_joints)} puntos).")
