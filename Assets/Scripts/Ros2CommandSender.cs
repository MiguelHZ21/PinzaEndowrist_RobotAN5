/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/

using UnityEngine;
using UnityEngine.UI;
using RosSharp.RosBridgeClient;
using RosSharp.RosBridgeClient.MessageTypes.Std;
using System.Collections;
using System.Collections.Generic;

// Alias para diferenciar entre RosSharp.RosBridgeClient.MessageTypes.Std.String y System.String
using StringMsg = RosSharp.RosBridgeClient.MessageTypes.Std.String;

/// <summary>
/// Nodo publicador central hacia ROS 2. 
/// Encargado de enrutar comandos de movimiento a la API, publicar posiciones para cinemática inversa/directa
/// y coordinar comandos de Paro (Stop) y cambio de Modos (Manual/Automático).
/// </summary>
public class Ros2CommandSender : MonoBehaviour
{
    [Header("Enlaces ROS 2")]
    private RosSocket rosSocket;
    private RosSharp.RosBridgeClient.Protocols.WebSocketSharpProtocol wsProtocol;
    private Dictionary<string, string> advertisedTopics = new Dictionary<string, string>();
    private string ikStatusSubId = null;
    private string apiResultSubId = null;
    private string trajStateSubId = null;
    private volatile bool isConnected = false;

    // Eventos de /trajectory_state ("ESTADO|ruta|detalle") publicados por Main_node (Run_node.py).
    // ESTADO = RUNNING | DONE | ABORTED | REJECTED | STOPPED. Se guardan con un contador global para
    // que cada panel consuma solo los eventos posteriores a su envío.
    private readonly object trajLock = new object();
    private readonly List<string> trajEvents = new List<string>();
    private int trajEventBase = 0;

    public bool IsConnected => isConnected;

    // Último movimiento (MoveJ/MoveL) rechazado por el controlador, informado por publisher_subscriber
    // en /api_command_result. null = sin rechazo desde la última llamada a ClearMotionFailure().
    private volatile string lastMotionFailure = null;
    public string LastMotionFailure => lastMotionFailure;
    public void ClearMotionFailure() { lastMotionFailure = null; }

    [Header("Tópicos")]
    public string commandTopic = "/api_command"; 
    public string inverseInputTopic = "/input_cartesian_position"; 
    public string directaInputTopic = "/input_joint_position"; 
    public string endoWristCommandTopic = "/endowrist_command"; 
    public string ikStatusTopic = "/ik_status"; 
    public string trajectoryPathTopic = "/input_cartesian_path";
    public string trajectoryStateTopic = "/trajectory_state";

    [Header("UI - Controles de Paro/Comando")]
    private InputField commandInputField; 
    private Button sendCommandButton;     
    public Button stopCommandButton;         
    public Button duplicateStopCommandButton; 

    [Header("UI - Paneles de Modo")]
    public GameObject modeManualPanel; 
    public GameObject modeAutoPanel;   

    // --- Estado Interno ---
    private bool lastManualState; 
    private bool lastAutoState;   

    void Start()
    {
        // Inicializar RosSocket con la URL del servidor ROSBridge
        wsProtocol = new RosSharp.RosBridgeClient.Protocols.WebSocketSharpProtocol("ws://localhost:9090");
        wsProtocol.OnConnected += (sender, args) =>
        {
            isConnected = true;
            Debug.Log("[ROS2 CONEXIÓN] ✅ Conectado exitosamente con ROSBridge WebSocket (ws://localhost:9090).");
        };
        wsProtocol.OnClosed += (sender, args) =>
        {
            isConnected = false;
            Debug.LogWarning("[ROS2 CONEXIÓN] ⚠️ Conexión perdida con ROSBridge WebSocket (ws://localhost:9090). Verifica que el servicio esté corriendo.");
        };

        rosSocket = new RosSocket(wsProtocol);

        // Asignar referencias de UI si están disponibles
        if (sendCommandButton != null && commandInputField != null)
        {
            sendCommandButton.onClick.AddListener(() => SendCommand(commandInputField.text.Trim()));
        }

        // Asignar funcionalidad al botón stop original (Paro y restablecimiento total)
        if (stopCommandButton != null)
        {
            stopCommandButton.onClick.AddListener(TriggerEmergencyStopAndReset);
        }

        // Asignar la misma funcionalidad al botón stop duplicado
        if (duplicateStopCommandButton != null)
        {
            duplicateStopCommandButton.onClick.AddListener(TriggerEmergencyStopAndReset);
        }

        // Registrar el publicador para el tópico de comandos
        rosSocket.Advertise<StringMsg>(commandTopic);
        advertisedTopics[commandTopic] = commandTopic;
        Debug.Log("[ROS2 INIT] Tópico anunciado: " + commandTopic);

        // Registrar el publicador para el tópico de cinemática inversa
        rosSocket.Advertise<StringMsg>(inverseInputTopic);
        advertisedTopics[inverseInputTopic] = inverseInputTopic;
        Debug.Log("[ROS2 INIT] Tópico anunciado: " + inverseInputTopic);

        // Registrar el publicador para el tópico de cinemática directa (si es necesario)
        rosSocket.Advertise<StringMsg>(directaInputTopic);
        advertisedTopics[directaInputTopic] = directaInputTopic;
        Debug.Log("[ROS2 INIT] Tópico anunciado: " + directaInputTopic);

        // Registrar el publicador para el tópico de posiciones de la pinza
        rosSocket.Advertise<StringMsg>(endoWristCommandTopic);
        advertisedTopics[endoWristCommandTopic] = endoWristCommandTopic;
        Debug.Log("[ROS2 INIT] Tópico anunciado: " + endoWristCommandTopic);

        // Suscribirse al tópico de diagnóstico de Cinemática Inversa (/ik_status)
        try
        {
            ikStatusSubId = rosSocket.Subscribe<StringMsg>(ikStatusTopic, OnIkStatusReceived);
            Debug.Log("[ROS2 INIT] Suscrito a diagnóstico de estado: " + ikStatusTopic);
        }
        catch (System.Exception ex)
        {
            Debug.LogWarning("[ROS2 INIT] No se pudo suscribir a " + ikStatusTopic + ": " + ex.Message);
        }

        // Resultado de cada comando del controlador ("OK|cmd|res|" o "FAIL|cmd|res|maincode,subcode")
        try
        {
            apiResultSubId = rosSocket.Subscribe<StringMsg>("/api_command_result", OnApiResultReceived);
        }
        catch (System.Exception ex)
        {
            Debug.LogWarning("[ROS2 INIT] No se pudo suscribir a /api_command_result: " + ex.Message);
        }

        // Estado de ejecución de las trayectorias enviadas a Main_node
        try
        {
            trajStateSubId = rosSocket.Subscribe<StringMsg>(trajectoryStateTopic, OnTrajectoryStateReceived);
        }
        catch (System.Exception ex)
        {
            Debug.LogWarning("[ROS2 INIT] No se pudo suscribir a " + trajectoryStateTopic + ": " + ex.Message);
        }

        lastManualState = modeManualPanel != null ? modeManualPanel.activeSelf : false;
        lastAutoState = modeAutoPanel != null ? modeAutoPanel.activeSelf : false;
    }

    /// <summary>
    /// Callback de recepción de diagnósticos desde el nodo Python (/ik_status)
    /// </summary>
    private void OnIkStatusReceived(StringMsg message)
    {
        if (message == null || string.IsNullOrEmpty(message.data)) return;

        string txt = message.data;
        if (txt.Contains("ERROR") || txt.Contains("SIN SOLUCION") || txt.Contains("RECHAZADA"))
        {
            Debug.LogError($"[ROS2 IK DIAGNÓSTICO] ❌ {txt}");
        }
        else if (txt.Contains("AVISO") || txt.Contains("singularidad") || txt.Contains("Muñeca singular"))
        {
            Debug.LogWarning($"[ROS2 IK DIAGNÓSTICO] ⚠️ {txt}");
        }
        else
        {
            Debug.Log($"[ROS2 IK DIAGNÓSTICO] ℹ️ {txt}");
        }
    }

    // Hilo de ROS: solo guarda el rechazo; los paneles lo consultan desde sus corrutinas.
    private void OnApiResultReceived(StringMsg message)
    {
        if (message == null || string.IsNullOrEmpty(message.data)) return;
        string[] p = message.data.Split('|');
        if (p.Length < 3 || p[0] != "FAIL") return;
        if (!(p[1].StartsWith("MoveJ") || p[1].StartsWith("MoveL") || p[1].StartsWith("Spline"))) return;
        string err = (p.Length > 3 && !string.IsNullOrEmpty(p[3])) ? p[3] : "";
        if (err == "" || err == "0,0")
        {
            // "Código 0" sin alarma: normalmente el driver no recibió la respuesta a tiempo (timeout de
            // 3 s de ROS_API.cpp), no un rechazo. Main_node decide con la telemetría.
            Debug.LogWarning($"[ROS2 ROBOT] ⚠️ {p[1]} sin confirmación del driver (código {p[2]}, sin alarma del controlador).");
            return;
        }
        lastMotionFailure = $"{p[1]} no aceptado: el controlador está en alarma (código {p[2]}, maincode,subcode={err})";
        Debug.LogError($"[ROS2 ROBOT] ❌ {lastMotionFailure}. Revisa la alarma del controlador y presiona STOP antes de reenviar.");
    }

    // Hilo de ROS: solo encola el evento; las corrutinas lo consumen en el hilo principal.
    private void OnTrajectoryStateReceived(StringMsg message)
    {
        if (message == null || string.IsNullOrEmpty(message.data)) return;
        lock (trajLock)
        {
            trajEvents.Add(message.data);
            if (trajEvents.Count > 200)
            {
                trajEvents.RemoveRange(0, 100);
                trajEventBase += 100;
            }
        }
    }

    private int TrajectoryEventCount
    {
        get { lock (trajLock) { return trajEventBase + trajEvents.Count; } }
    }

    private bool TryGetTrajectoryEvent(int index, out string ev)
    {
        lock (trajLock)
        {
            int i = index - trajEventBase;
            if (i >= 0 && i < trajEvents.Count) { ev = trajEvents[i]; return true; }
        }
        ev = null;
        return false;
    }

    /// <summary>
    /// Envía un archivo de trayectoria a Main_node (/input_cartesian_path) y espera su resultado en
    /// /trajectory_state. Main_node aplica la política de cada modo (articular sin delay: spline sin
    /// validación; articular con delay: llegada ±2° con tiempo prudente; cartesiano: ±2° obligatorio).
    /// onDone(ok, detalle) se llama exactamente una vez, salvo que la corrutina se detenga con STOP.
    /// </summary>
    public IEnumerator RunTrajectoryFile(string path, string tag, System.Action<bool, string> onDone)
    {
        int cursor = TrajectoryEventCount;
        SendCommandToTopic(trajectoryPathTopic, path);
        float t = 0f, sinConexion = 0f;
        bool started = false;
        while (true)
        {
            while (cursor < TrajectoryEventCount)
            {
                string ev;
                if (!TryGetTrajectoryEvent(cursor, out ev)) { cursor = TrajectoryEventCount; break; }
                cursor++;
                string[] p = ev.Split(new[] { '|' }, 3);
                if (p.Length < 2 || p[1] != path) continue;
                string detalle = p.Length > 2 ? p[2] : "";
                if (p[0] == "RUNNING")
                {
                    started = true;
                    Debug.Log($"[{tag}] ▶️ Main_node ejecutando la trayectoria...");
                    continue;
                }
                bool ok = p[0] == "DONE";
                if (onDone != null) onDone(ok, ok ? detalle : $"{p[0]}: {detalle}");
                yield break;
            }

            if (!started && t >= 5f)
            {
                if (onDone != null) onDone(false, "Main_node no respondió en 5 s (¿está corriendo Run_node.py?)");
                yield break;
            }
            sinConexion = isConnected ? 0f : sinConexion + 0.1f;
            if (sinConexion >= 10f)
            {
                if (onDone != null) onDone(false, "se perdió la conexión con ROSBridge durante la ejecución");
                yield break;
            }
            yield return new WaitForSeconds(0.1f);
            t += 0.1f;
        }
    }

    void Update()
    {
        // Detectar cambios en el estado del panel de modo manual
        if (modeManualPanel != null && modeManualPanel.activeSelf != lastManualState)
        {
            lastManualState = modeManualPanel.activeSelf;
            if (lastManualState) // Si el modo manual se activa
            {
                if (modeAutoPanel != null) modeAutoPanel.SetActive(false);
                Debug.Log("[MODO] Activando Modo Manual. Enviando configuración de reposo...");
                SendCommand("DragTeachSwitch(0)");
                SendCommand("SplineEnd()");
                SendCommand("ResetAllError()");
            }
        }

        // Detectar cambios en el estado del panel de modo automático
        if (modeAutoPanel != null && modeAutoPanel.activeSelf != lastAutoState)
        {
            lastAutoState = modeAutoPanel.activeSelf;
            if (lastAutoState) // Si el modo automático se activa
            {
                if (modeManualPanel != null) modeManualPanel.SetActive(false);
                Debug.Log("[MODO] Activando Modo Automático (DragTeachSwitch(1))...");
                SendCommand("DragTeachSwitch(1)");
            }
        }
    }

    // Método para enviar un comando al tópico principal de comandos
    public void SendCommand(string command)
    {
        if (rosSocket == null)
        {
            Debug.LogError($"[ROS2 ERROR] No se puede enviar '{command}': RosSocket no está inicializado.");
            return;
        }

        try
        {
            Debug.Log($"[ROS2 ROBOT] 🚀 Publicando en '{commandTopic}': {command}");
            rosSocket.Publish(commandTopic, new StringMsg { data = command });
        }
        catch (System.Exception ex)
        {
            Debug.LogError($"[ROS2 ERROR] Fallo al publicar en '{commandTopic}': {ex.Message}");
        }
    }

    // Método para publicar las posiciones de la pinza (shaft, wrist, jaw_dx, jaw_sx) al tópico /endowrist_command
    // Formato del mensaje: "shaft,wrist,jaw_dx,jaw_sx"
    public void SendEndoWristCommand(float[] pinzaPositions)
    {
        if (pinzaPositions == null || pinzaPositions.Length < 4)
        {
            Debug.LogWarning("[ROS2 SERVOS] Arreglo de pinza nulo o con menos de 4 valores. No se envía comando.");
            return;
        }

        if (rosSocket == null)
        {
            Debug.LogError("[ROS2 ERROR] No se puede enviar comando de pinza: RosSocket no está inicializado.");
            return;
        }

        string msg = string.Format(
            System.Globalization.CultureInfo.InvariantCulture,
            "{0:F6},{1:F6},{2:F6},{3:F6}",
            pinzaPositions[0], pinzaPositions[1], pinzaPositions[2], pinzaPositions[3]);

        try
        {
            Debug.Log($"[ROS2 SERVOS] 🦾 Publicando en '{endoWristCommandTopic}': {msg} (shaft={pinzaPositions[0]:F2}°, wrist={pinzaPositions[1]:F2}°, jawDx={pinzaPositions[2]:F2}°, jawSx={pinzaPositions[3]:F2}°)");
            rosSocket.Publish(endoWristCommandTopic, new StringMsg { data = msg });
        }
        catch (System.Exception ex)
        {
            Debug.LogError($"[ROS2 ERROR] Fallo al publicar en '{endoWristCommandTopic}': {ex.Message}");
        }
    }

    // Método para enviar un comando a un tópico específico
    public void SendCommandToTopic(string topic, string command)
    {
        if (rosSocket == null)
        {
            Debug.LogError($"[ROS2 ERROR] No se puede enviar a '{topic}': RosSocket no está inicializado.");
            return;
        }

        try
        {
            if (!advertisedTopics.ContainsKey(topic))
            {
                rosSocket.Advertise<StringMsg>(topic);
                advertisedTopics[topic] = topic;
                Debug.Log("[ROS2 INIT] Tópico anunciado dinámicamente: " + topic);
            }
            Debug.Log($"[ROS2 TÓPICO] 📡 Publicando en '{topic}': {command}");
            rosSocket.Publish(topic, new StringMsg { data = command });
        }
        catch (System.Exception ex)
        {
            Debug.LogError($"[ROS2 ERROR] Fallo al publicar en '{topic}': {ex.Message}");
        }
    }

    // Corrutina para enviar comandos de JOG con retraso
    private IEnumerator SendJogCommandsWithDelay()
    {
        SendCommand("StartJOG(0,6,0,100)");
        yield return new WaitForSeconds(1.32f); // Retraso de 1.32 segundos
        SendCommand("StartJOG(0,6,1,100)");
    }

    /// <summary>
    /// Detiene inmediatamente cualquier ejecución en Unity, Main_node y el controlador del robot,
    /// limpiando errores y dejando el sistema listo sin necesidad de reiniciar nodos.
    /// </summary>
    public void TriggerEmergencyStopAndReset()
    {
        Debug.LogWarning("[STOP] 🛑 Botón STOP presionado: deteniendo corrutinas, trayectorias en curso y limpiando errores del controlador...");

        var art = FindObjectOfType<ControlArticular>();
        if (art != null) art.AbortExecutionOnStop();

        var cart = FindObjectOfType<CartesianStateWriterNew>();
        if (cart != null) cart.AbortExecutionOnStop();

        var rec = FindObjectOfType<recordPanel>();
        if (rec != null) rec.AbortExecutionOnStop();

        SendCommand("SplineEnd()");
        SendCommand("StopMotion()");
        SendCommand("ResetAllError()");
        ClearMotionFailure();
    }

    void OnDestroy()
    {
        // Cerrar la conexión RosSocket al destruir el objeto
        if (rosSocket != null)
        {
            if (!string.IsNullOrEmpty(ikStatusSubId))
            {
                try
                {
                    rosSocket.Unsubscribe(ikStatusSubId);
                }
                catch {}
            }
            if (!string.IsNullOrEmpty(apiResultSubId))
            {
                try { rosSocket.Unsubscribe(apiResultSubId); } catch {}
            }
            if (!string.IsNullOrEmpty(trajStateSubId))
            {
                try { rosSocket.Unsubscribe(trajStateSubId); } catch {}
            }

            foreach (var topic in advertisedTopics.Values)
            {
                try
                {
                    rosSocket.Unadvertise(topic);
                    Debug.Log("[ROS2 DESCONEXIÓN] Tópico desanunciado: " + topic);
                }
                catch {}
            }
            rosSocket.Close();
            Debug.Log("[ROS2 DESCONEXIÓN] RosSocket cerrado.");
        }
    }
}
