# Interfaz Unity 3D y Plataforma de Control — Robot AN5 (FAIRINO FR5) + Pinza EndoWrist Xi
==================================================================================

Este proyecto integra un gemelo digital interactivo en **Unity 3D**, middleware **ROS 2 Humble** y cinemática analítica cerrada en **Python** para el control coordinado del robot colaborativo de 6 GDL **AN5 (FAIRINO FR5)** y la pinza quirúrgica de 4 GDL **EndoWrist Xi** accionada por servomotores de bus **ST3215**.

La pinza quirúrgica EndoWrist Xi cuenta con 4 grados de libertad:
- **`shaft` (`Endo_eje`)**: Rotación axial del vástago ($[-180^\circ, +180^\circ]$).
- **`wrist` (`Endo_muneca`)**: Flexión/inclinación de la muñeca ($[-70^\circ, +70^\circ]$).
- **`jaw_dx` / `jaw_sx` (`Endo_mandibula_dx/sx`)**: Apertura independiente de mandíbulas ($[-60^\circ, +60^\circ]$).

Características principales:
- **Interacción con el usuario** mediante interfaz gráfica en Unity 3D (Modos Manual Articular, Manual Cartesiano, Panel EndoWrist, Grabación Free Drive y Ejecución/Preview de trayectorias TXT).
- **Seguridad operativa multicapa** (`SafetyRobot.cs` en Unity y validación redundante en Python con distancia angular mínima en $\pm 180^\circ$).
- **Sincronización en lazo cerrado** entre el brazo robótico AN5 y la pinza EndoWrist Xi sobre ROS 2 Humble.

## 🚀 Estructura del Proyecto

El repositorio está organizado en dos grandes módulos principales:

### 📁 Main_node
Contiene la lógica de control, cinemática y gestión de trayectorias del robot y la pinza.
- **fr5_kinematics.py**: Módulo de cinemática directa e inversa analítica cerrada del robot AN5 (FR5).
- **ST3215_kinematics.py**: Módulo para el control de los servomotores ST3215 de la pinza EndoWrist Xi.
- **fr5_trajectory_manager.py**: Gestor de validación y ejecución de trayectorias en modos `con_pinza` y `sin_pinza`.
- **Run_node.py**: Nodo principal ROS 2 para la integración con el robot y la pinza.

### 📁 ros2_ws
Workspace de ROS 2 Humble con los paquetes de comunicación hacia el robot FAIRINO FR5:
- **frhal_msgs**: Mensajes y servicios (`FRState`, `ROSCmdInterface`) del driver.
- **fr_ros2**: Nodo C++ de interfaz con el robot real.
- **code**: Nodo puente `publisher_subscriber.py` (comunicación XML-RPC con el robot y tópicos ROS 2 hacia `Main_node`).

### 📁 Pruebas Servo
Herramienta visual 3D interactiva (`app_caracterizacion_pinza.html`) y scripts para caracterizar la cinemática de la pinza EndoWrist Xi con discos libres.

### 📁 Emulador
Simulador (`simulador_completo.py`) para probar la interfaz Unity sin hardware físico conectado.

### 📁 Proyecto Unity (Raíz: `Assets/`, `Packages/`, `ProjectSettings/`)
Contiene la aplicación de interfaz gráfica desarrollada en Unity 3D.
- **Assets/**: Modelos 3D del robot, escena principal (`Scenes/SampleScene.unity`), scripts y recursos visuales.

## 🛠️ Instalación y Configuración

### Prerrequisitos
- **ROS 2 Humble** instalado (y `ros-humble-rosbridge-suite` para la conexión WebSocket con Unity).
- **Python 3.8+**.
- **Unity** (2022.3 LTS recomendado).

### Instalación del Workspace ROS 2 (`ros2_ws`)
```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

### Instalación de `Main_node`
1. Ve a la carpeta `Main_node` e instala las dependencias de Python:
   ```bash
   cd Main_node
   pip install -r requirements.txt
   ```

### Instalación del Frontend (Unity)
1. Abre **Unity Hub** -> **Add** -> selecciona la carpeta raíz del repositorio (`Interfaz Unity AN5`).

## ⚙️ Uso

### Ejecutar el Backend (ROS 2)
1. En una terminal, lanza el puente WebSocket de ROSBridge:
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 launch rosbridge_server rosbridge_websocket_launch.xml
   ```
2. En otra terminal, lanza el nodo del robot (`ros2_ws`) y el nodo principal (`Main_node`):
   ```bash
   source /opt/ros/humble/setup.bash
   source ros2_ws/install/setup.bash
   ros2 run code publisher_subscriber
   ```
   ```bash
   # En otra terminal (Main_node)
   source /opt/ros/humble/setup.bash
   cd Main_node
   python3 Run_node.py
   ```
3. En Unity, abre `Assets/Scenes/SampleScene.unity` y presiona **Play**.


