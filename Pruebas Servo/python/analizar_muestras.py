#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Lanzador de la App Visual de Caracterización y Analizador Matricial (Nombres y Rangos de Unity)
===============================================================================================
Articulaciones de Unity (/endowrist_command y /current_endowrist_position):
  1) Shaft  (Endo_eje)          : [-180°, 180°]
  2) Wrist  (Endo_muneca)       : [-70°, 70°]
  3) JawDx  (Endo_mandibula_dx) : [-60°, 60°]
  4) JawSx  (Endo_mandibula_sx) : [-60°, 60°]

Uso:
  1) Para abrir la interfaz gráfica interactiva 3D en el navegador:
       python analizar_muestras.py

  2) Para analizar un archivo CSV o JSON exportado desde la interfaz:
       python analizar_muestras.py caracterizacion_pinza_xi_unity.csv
       python analizar_muestras.py caracterizacion_pinza_xi_unity.json
"""

import csv
import json
import os
import sys
import webbrowser


def invert_4x4(matrix):
    """Invierte una matriz 4x4 mediante eliminación Gauss-Jordan en Python puro."""
    n = 4
    aug = [
        [float(matrix[i][j]) for j in range(n)] + [1.0 if i == k else 0.0 for k in range(n)]
        for i in range(n)
    ]
    for i in range(n):
        max_row = max(range(i, n), key=lambda r: abs(aug[r][i]))
        if abs(aug[max_row][i]) < 1e-9:
            return None
        aug[i], aug[max_row] = aug[max_row], aug[i]
        pivot = aug[i][i]
        for j in range(2 * n):
            aug[i][j] /= pivot
        for k in range(n):
            if k != i:
                factor = aug[k][i]
                for j in range(2 * n):
                    aug[k][j] -= factor * aug[i][j]
    return [row[n:] for row in aug]


def load_samples(filepath):
    """Carga las muestras desde un archivo .csv o .json exportado por la app."""
    ext = os.path.splitext(filepath)[1].lower()
    samples = []
    if ext == ".json":
        with open(filepath, "r", encoding="utf-8") as f:
            data = json.load(f)
            raw_list = data.get("samples", data) if isinstance(data, dict) else data
            for row in raw_list:
                samples.append({
                    "shaft": float(row.get("shaft", row.get("roll", 0.0))),
                    "wrist": float(row.get("wrist", row.get("pitch", 0.0))),
                    "jaw_dx": float(row.get("jaw_dx", row.get("jaw1", 0.0))),
                    "jaw_sx": float(row.get("jaw_sx", row.get("jaw2", 0.0))),
                    "d1": float(row["d1"]),
                    "d2": float(row["d2"]),
                    "d3": float(row["d3"]),
                    "d4": float(row["d4"]),
                })
    elif ext == ".csv":
        with open(filepath, "r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                samples.append({
                    "shaft": float(row.get("Shaft_deg", row.get("Roll_deg", 0.0))),
                    "wrist": float(row.get("Wrist_deg", row.get("Pitch_deg", 0.0))),
                    "jaw_dx": float(row.get("JawDx_deg", row.get("Mandibula1_deg", 0.0))),
                    "jaw_sx": float(row.get("JawSx_deg", row.get("Mandibula2_deg", 0.0))),
                    "d1": float(row["Disco1_deg"]),
                    "d2": float(row["Disco2_deg"]),
                    "d3": float(row["Disco3_deg"]),
                    "d4": float(row["Disco4_deg"]),
                })
    else:
        raise ValueError(f"Formato no soportado: {ext}. Usa .csv o .json")
    return samples


def compute_matrices(samples):
    """Resuelve por mínimos cuadrados: [d1, d2, d3, d4]^T = M * [shaft, wrist, jaw_dx, jaw_sx]^T."""
    home = next(
        (
            s for s in samples
            if abs(s["shaft"]) < 0.1 and abs(s["wrist"]) < 0.1 and abs(s["jaw_dx"]) < 0.1 and abs(s["jaw_sx"]) < 0.1
        ),
        {"d1": 0.0, "d2": 0.0, "d3": 0.0, "d4": 0.0},
    )

    Q = [[s["shaft"], s["wrist"], s["jaw_dx"], s["jaw_sx"]] for s in samples]
    D = [[s["d1"] - home["d1"], s["d2"] - home["d2"], s["d3"] - home["d3"], s["d4"] - home["d4"]] for s in samples]

    QtQ = [[0.0] * 4 for _ in range(4)]
    QtD = [[0.0] * 4 for _ in range(4)]

    for q_row, d_row in zip(Q, D):
        for i in range(4):
            for j in range(4):
                QtQ[i][j] += q_row[i] * q_row[j];
                QtD[i][j] += q_row[i] * d_row[j];

    for i in range(4):
        QtQ[i][i] += 1e-6

    QtQ_inv = invert_4x4(QtQ)
    if QtQ_inv is None:
        raise RuntimeError("No se pudo invertir Q^T*Q. Asegúrate de incluir muestras de Shaft, Wrist, JawDx y JawSx.")

    M = [[0.0] * 4 for _ in range(4)]
    for dof in range(4):
        for disc in range(4):
            val = sum(QtQ_inv[dof][m] * QtD[m][disc] for m in range(4))
            M[disc][dof] = 0.0 if abs(val) < 1e-3 else round(val, 4)

    M_inv = invert_4x4(M)
    return M, M_inv


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    html_path = os.path.abspath(os.path.join(script_dir, "..", "app_caracterizacion_pinza.html"))

    if len(sys.argv) < 2:
        print("=" * 72)
        print(" Abriendo el Caracterizador Visual 3D de la Pinza EndoWrist Xi...")
        print(f" Archivo: {html_path}")
        print("=" * 72)
        webbrowser.open(f"file://{html_path}")
        return

    filepath = sys.argv[1]
    samples = load_samples(filepath)
    print(f"\nSe cargaron {len(samples)} muestras desde '{filepath}'.")
    M, M_inv = compute_matrices(samples)

    print("\n1. MATRIZ DE ACOPLAMIENTO DIRECTA M (Unity -> Discos):")
    print("   [d1, d2, d3, d4]^T = M * [Shaft, Wrist, JawDx, JawSx]^T\n")
    print("             Shaft      Wrist      JawDx      JawSx")
    for i, row in enumerate(M, start=1):
        print(f"Disco {i}: [" + " ".join(f"{v:10.4f}" for v in row) + " ]")

    if M_inv:
        names = ["Shaft   ", "Wrist   ", "JawDx   ", "JawSx   "]
        print("\n2. MATRIZ DESACOPLADORA INVERSA M^-1 (Discos -> Unity):")
        print("             Disco 1    Disco 2    Disco 3    Disco 4")
        for name, row in zip(names, M_inv):
            print(f"{name}: [" + " ".join(f"{v:10.4f}" for v in row) + " ]")


if __name__ == "__main__":
    main()
