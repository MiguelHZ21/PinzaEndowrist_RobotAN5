# Guía de Caracterización Visual (Discos Libres) y Control de Servos ST3215 — Pinza EndoWrist Xi

Esta carpeta contiene todo lo necesario para **caracterizar la pinza da Vinci Xi (ProGrasp EndoWrist)** con los discos libres (sin riesgo de sobretensión en las guayas) y para controlar los **4 servomotores ST3215** con la placa **ESP32 (Waveshare)**.

---

## 1. Contenido de la Carpeta

```text
Pruebas Servo/
├── INSTRUCCIONES.md                           <-- Esta guía paso a paso
├── app_caracterizacion_pinza.html             <-- Software Visual 3D (Doble clic para abrir en cualquier navegador)
├── firmware/
│   ├── 1_asignar_id_servo/
│   │   └── 1_asignar_id_servo.ino             <-- Programa para asignar ID (1, 2, 3, 4) a cada servo
│   └── 2_control_4_servos_esp32/
│       └── 2_control_4_servos_esp32.ino       <-- Firmware principal de control y telemetría (4 servos)
└── python/
    ├── requirements.txt                       <-- Dependencia para control por USB (pyserial>=3.5)
    ├── analizar_muestras.py                   <-- Abre la app visual 3D o calcula la matriz desde un .CSV/.JSON
    └── control_servos.py                      <-- Consola interactiva para mover y leer los 4 servos por USB
```

---

## 2. Parte 1: Caracterización Manual con Discos Libres (Sin Servos)

No necesitas instalar librerías ni conectar el ESP32 para esta etapa:
- **Cómo abrir el programa:** Haz **doble clic** sobre **`app_caracterizacion_pinza.html`** (se abrirá en Chrome, Edge o Firefox y funciona **100% sin internet**), o ejecuta `python python/analizar_muestras.py`.

### 2.1. Convención de los 4 Discos Activos (Panel Izquierdo)
Mirando de frente la placa gris de los discos con el **eje negro saliendo hacia arriba**:
- **Disco Superior Izquierdo (Blanco):** Inactivo (sin uso).
- **Disco 1 (Superior Derecho - Blanco):** `0°` = Raya azul horizontal hacia la **derecha (3 en punto)**.
- **Disco 2 (Central - Gris):** `0°` = Raya azul horizontal hacia la **derecha (3 en punto)**.
- **Disco 3 (Inferior Izquierdo - Dentado):** `0°` = Raya azul horizontal hacia la **derecha (3 en punto)**.
- **Disco 4 (Inferior Derecho - Dentado):** `0°` = Raya azul horizontal hacia la **derecha (3 en punto)**.

> **Tip:** Puedes girar cada disco arrastrándolo con el ratón, con los botones de paso, escribiendo el ángulo o usando **`📷 Calcar Foto`** para superponer una fotografía tomada con el celular.

### 2.2. Nombres y Rangos de las 4 Articulaciones de Unity (Panel Derecho)
El modelo 3D incluye en su base el **cuerpo rectangular completo de la carcasa (`CUERPO PROGRASP`)** para guiarte visualmente sobre qué lado es arriba (lomo del eje) y qué lado es abajo (lado hacia donde se extiende el cuerpo con los discos D3 y D4):

1. **`Shaft` (`Endo_eje`):** Rango **`-180°` a `+180°`** — Giro del eje negro.
2. **`Wrist` (`Endo_muneca`):** Rango **`-70°` a `+70°`** — Flexión del eslabón intermedio `"IS"`:
   - **Positivo (`+`):** flexiona **hacia adentro** (hacia el lado del cuerpo rectangular / discos inferiores).
   - **Negativo (`-`):** flexiona **hacia afuera** (hacia el lomo superior).
3. **`JawDx` (`Endo_mandibula_dx`):** Rango **`-60°` a `+60°`** — Mueve de forma **independiente la mandíbula derecha** (punta naranja en el modelo 3D). Valores positivos (`+`) la abren hacia afuera; negativos (`-`) la cierran/inclinan al lado opuesto. Abierta = `[0, 0, +25, +25]`, cerrada = `[0, 0, 0, 0]`; es la convención con la que se midió la matriz M y la que usan Unity y el generador.
4. **`JawSx` (`Endo_mandibula_sx`):** Rango **`-60°` a `+60°`** — Mueve de forma **independiente la mandíbula izquierda** (punta morada en el modelo 3D). Valores positivos (`+`) la abren hacia afuera; con signos opuestos en `JawDx`/`JawSx` la pinza se inclina (vista frontal "IS"): `[0, 0, 30, -30]` derecha, `[0, 0, -30, 30]` izquierda.

### 2.3. Protocolo para Tomar y Exportar las Muestras
1. **Muestra Home (`[0, 0, 0, 0]`):** Coloca la pinza física completamente recta y cerrada, y alinea las **4 rayas azules a `0°` (hacia la derecha)**. En la app verifica que todo esté en `0°` y pulsa **`💾 Guardar Muestra Actual`**.
2. **Muestras de `Shaft`:** Gira el eje negro a mano (ej. `+90°` y `-90°`), replica la pose en el slider `Shaft`, ajusta el ángulo al que llegó el **Disco 1** y guarda cada muestra.
3. **Muestras de `Wrist`:** Flexiona la muñeca `"IS"` hacia adentro (`+45°`, `+70°`) y hacia afuera (`-45°`, `-70°`), replica el ángulo en `Wrist`, registra las posiciones a las que llegaron los **Discos 2, 3 y 4** y guarda cada muestra.
4. **Muestras de `JawDx` y `JawSx`:** Mueve individualmente cada mandíbula (`JawDx` y `JawSx` a `+30°`, `+60°`, `-30°`, `-60°`) y ambas juntas; registra los ángulos de los **Discos 3 y 4** y guarda cada muestra.
5. **Cálculo y Exportación:**
   - Pulsa **`🧮 Calcular Matriz y Desacoplador`** para ver en pantalla la matriz directa $\mathbf{M}$ y la inversa $\mathbf{M}^{-1}$.
   - Pulsa **`📥 Exportar CSV`** y **`📦 Exportar JSON`** y envía los archivos generados (`caracterizacion_pinza_xi_unity.csv` y `.json`).

---

## 3. Parte 2: Instalación y Uso con el ESP32 y los 4 Servos ST3215

### 3.1. Qué instalar en Arduino IDE
1. **Arduino IDE 2.x** con el soporte para placas **ESP32** (`ESP32 Dev Module`):
   - URL del Gestor de Placas: `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
2. **Librerías desde el Gestor de Librerías de Arduino IDE:**
   - `SCServo` (librería Waveshare/Feetech para servos ST3215)
   - `Adafruit SSD1306`
   - `Adafruit GFX Library`
   - `Adafruit NeoPixel`

### 3.2. Asignar IDs (1, 2, 3 y 4) y Cargar Firmware
1. Conecta **un solo servo a la vez**, sube `firmware/1_asignar_id_servo/1_asignar_id_servo.ino` y desde el Monitor Serie (`115200` baudios) asigna los IDs `1`, `2`, `3` y `4`.
2. Conecta los 4 servos en cadena y sube `firmware/2_control_4_servos_esp32/2_control_4_servos_esp32.ino`.

### 3.3. Ejecutar el Control por USB en Python
Dentro de la carpeta `python/`:
```bash
pip install -r requirements.txt
python control_servos.py
```
