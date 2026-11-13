/***************************************************************
Autores:    Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
***************************************************************/

using UnityEngine;
using RosSharp.RosBridgeClient;
using System;

// Alias para diferenciar entre RosSharp y System
using StringMsg = RosSharp.RosBridgeClient.MessageTypes.Std.String;

/// <summary>
/// Suscriptor que recibe los comandos de posición enviados a la pinza (EndoWrist)
/// en el tópico unificado /endowrist_command (std_msgs/String).
/// NOTA: Los valores llegan en GRADOS ("shaft,wrist,jaw_dx,jaw_sx") y se pasan al JointStateWriter.
/// </summary>
public class EndoWristPathSubscriber : MonoBehaviour
{
    [Header("Componentes Robot URDF")]
    [Tooltip("Escritores de estado para actualizar la rotación de cada articulación de la pinza.")]
    public JointStateWriter shaft;
    public JointStateWriter wrist;
    public JointStateWriter jawDx;
    public JointStateWriter jawSx;

    // --- Enlaces ROS 2 ---
    private RosConnector rosConnector;
    private RosSocket rosSocket;
    private string topicId;
    private string topic = "/endowrist_command";

    // --- Sincronización ROS a Unity (Hilos) ---
    private readonly object lockObj = new object();
    private float[] pendingValues = null;

    void Awake()
    {
        // Deshabilitado por diseño: la pinza virtual solo debe actualizarse con la telemetría
        // física de los sensores (/current_endowrist_position gestionado por EndoWristSubscriber).
        enabled = false;
    }

    void Start()
    {
        rosConnector = GetComponent<RosConnector>();
        if (rosConnector == null)
        {
            Debug.LogError("EndoWristPathSubscriber: RosConnector no encontrado en el mismo GameObject.");
            return;
        }

        StartCoroutine(WaitAndSubscribe());
    }

    private System.Collections.IEnumerator WaitAndSubscribe()
    {
        // Esperar a que RosConnector esté conectado
        while (!rosConnector.IsConnected.WaitOne(0))
        {
            yield return null;
        }

        rosSocket = rosConnector.RosSocket;
        topicId = rosSocket.Subscribe<StringMsg>(topic, OnMessageReceived, queue_length: 1);
        Debug.Log("EndoWristPathSubscriber: Suscrito al tópico " + topic);
    }

    private void OnMessageReceived(StringMsg message)
    {
        try
        {
            string[] parts = message.data.Split(',');
            if (parts.Length < 4)
            {
                Debug.LogWarning("EndoWristPathSubscriber: mensaje con menos de 4 valores: " + message.data);
                return;
            }

            float[] values = new float[4];
            for (int i = 0; i < 4; i++)
            {
                values[i] = float.Parse(parts[i], System.Globalization.CultureInfo.InvariantCulture);
            }

            // Encolar para el hilo principal
            lock (lockObj)
            {
                pendingValues = values;
            }
        }
        catch (Exception ex)
        {
            Debug.LogError("EndoWristPathSubscriber: Error al parsear mensaje: " + ex.Message);
        }
    }

    void Update()
    {
        float[] values = null;
        lock (lockObj)
        {
            if (pendingValues != null)
            {
                values = pendingValues;
                pendingValues = null;
            }
        }

        if (values != null)
        {
            // Escribir los valores en los JointStateWriter de la pinza
            if (shaft != null) shaft.Write(values[0]);
            if (wrist != null) wrist.Write(values[1]);
            if (jawDx != null) jawDx.Write(values[2]);
            if (jawSx != null) jawSx.Write(values[3]);

            Debug.Log($"EndoWristPathSubscriber (/endowrist_command): Pinza aplicada -> shaft={values[0]:F4}, wrist={values[1]:F4}, jaw_dx={values[2]:F4}, jaw_sx={values[3]:F4}");
        }
    }

    void OnDestroy()
    {
        if (rosSocket != null && !string.IsNullOrEmpty(topicId))
        {
            try
            {
                rosSocket.Unsubscribe(topicId);
            }
            catch {}
        }
    }
}
