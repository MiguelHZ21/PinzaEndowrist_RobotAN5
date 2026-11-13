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
    private volatile bool isConnected = false;

    public bool IsConnected => isConnected;

    [Header("Tópicos")]
    public string commandTopic = "/api_command"; 
    public string inverseInputTopic = "/input_cartesian_position"; 
    public string directaInputTopic = "/input_joint_position"; 
    public string endoWristCommandTopic = "/endowrist_command"; 
    public string ikStatusTopic = "/ik_status"; 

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

        // Asignar funcionalidad al botón stop original
        if (stopCommandButton != null)
        {
            stopCommandButton.onClick.AddListener(() => SendCommand("SplineEnd()"));
            stopCommandButton.onClick.AddListener(() => SendCommand("StopMotion()"));
            stopCommandButton.onClick.AddListener(() => SendCommand("ResetAllError()"));
            stopCommandButton.onClick.AddListener(() => StartCoroutine(SendJogCommandsWithDelay()));
        }

        // Asignar la misma funcionalidad al botón stop duplicado
        if (duplicateStopCommandButton != null)
        {
            duplicateStopCommandButton.onClick.AddListener(() => SendCommand("SplineEnd()"));
            duplicateStopCommandButton.onClick.AddListener(() => SendCommand("StopMotion()"));
            duplicateStopCommandButton.onClick.AddListener(() => SendCommand("ResetAllError()"));
            duplicateStopCommandButton.onClick.AddListener(() => StartCoroutine(SendJogCommandsWithDelay()));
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
                SendCommand("StartJOG(0,6,0,100)");
                SendCommand("StartJOG(0,6,1,100)");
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
