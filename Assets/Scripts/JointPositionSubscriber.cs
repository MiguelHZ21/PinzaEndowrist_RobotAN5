/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/

using System;
using System.Globalization;
using UnityEngine;
using RosSharp.RosBridgeClient;

// Alias para el tipo de mensaje ROS estándar String
using RosString = RosSharp.RosBridgeClient.MessageTypes.Std.String;

/// <summary>
/// Suscriptor para el tópico /current_joint_position.
/// Recibe las posiciones actuales de las articulaciones del robot real
/// y las propaga a la simulación URDF y a la interfaz de usuario.
/// </summary>
public class JointPositionSubscriber : UnitySubscriber<RosString>
{
    [Header("Componentes Robot URDF")]
    [Tooltip("Escritores de estado para actualizar la rotación del robot virtual.")]
    public JointStateWriter[] jointStateWriters;

    [Header("Estado Interno")]
    private bool isUpdating = true;
    public event Action<float[]> OnJointPositionsUpdated;
    private float[] lastPositions = (float[])RobotHomeConfig.DefaultJoints.Clone();
    private bool firstTelemetryReceived = false;

    [Header("Modo Freeze")]
    public bool freezeMode = false;

    public float freezeThresholdDeg = 0.5f;

    protected override void Start()
    {
        lastPositions = RobotHomeConfig.GetConfiguredHomeJoints();

        // Configurar el tópico ANTES de base.Start() para evitar condición de carrera en el hilo de suscripción
        Topic = "/current_joint_position";
        base.Start();

        Debug.Log("[Robot INIT] Suscrito a telemetría de articulaciones FR5: " + Topic);
    }

    protected override void ReceiveMessage(RosString message)
    {
        if (!isUpdating)
            return;

        string[] parts = message.data.Split(',');

        if (parts.Length != jointStateWriters.Length)
        {
            Debug.LogError($"[Robot Telemetría] ❌ Cantidad de articulaciones incorrecta en '{Topic}'. Esperados: {jointStateWriters.Length}, recibidos: {parts.Length}");
            return;
        }

        float[] newPositions = new float[jointStateWriters.Length];

        for (int i = 0; i < jointStateWriters.Length; i++)
        {
            if (!float.TryParse(
                parts[i],
                NumberStyles.Float,
                CultureInfo.InvariantCulture,
                out float degValue))
            {
                Debug.LogError($"[Robot Telemetría] ❌ No se pudo convertir articulación {i + 1}: '{parts[i]}'");
                return;
            }

            newPositions[i] = degValue;
        }

        if (!firstTelemetryReceived)
        {
            firstTelemetryReceived = true;
            Debug.Log($"[Robot Telemetría] ✅ Primera telemetría articular FR5 recibida en '{Topic}': [{string.Join(", ", parts)}]");
        }

        float computedMaxDiff = 0f;

        for (int i = 0; i < newPositions.Length; i++)
        {
            float diff = Mathf.Abs(newPositions[i] - lastPositions[i]);

            if (diff > computedMaxDiff)
                computedMaxDiff = diff;
        }

        // Reducido para permitir movimientos muy pequeños
        if (computedMaxDiff >= 0.0001f)
        {
            foreach (var writer in jointStateWriters)
            {
                writer.InterpolationEnabled = false;
                writer.UnlockWriting();
            }

            for (int i = 0; i < jointStateWriters.Length; i++)
            {
                float jointRad = newPositions[i] * Mathf.Deg2Rad;
                jointStateWriters[i].Write(jointRad);
            }

            lastPositions = (float[])newPositions.Clone();
        }
        else if (freezeMode && computedMaxDiff < freezeThresholdDeg)
        {
            OnJointPositionsUpdated?.Invoke(newPositions);
            return;
        }
        else
        {
            foreach (var writer in jointStateWriters)
            {
                writer.InterpolationEnabled = true;
                writer.UnlockWriting();
            }
        }

        OnJointPositionsUpdated?.Invoke(newPositions);
    }

    public float[] GetLastKnownPositions()
    {
        return (float[])lastPositions.Clone();
    }

    /// <summary>Indica si ya se ha recibido al menos una lectura válida de telemetría desde ROS.</summary>
    public bool HasReceivedTelemetry()
    {
        return firstTelemetryReceived;
    }

    public void StopUpdating()
    {
        isUpdating = false;
    }

    public void StartUpdating()
    {
        isUpdating = true;
        if (firstTelemetryReceived)
        {
            ForceSyncToLastKnown();
        }
    }

    /// <summary>
    /// Fuerza la actualización inmediata de los JointStateWriters y suscriptores UI con la última
    /// posición real recibida del robot físico (aunque el robot esté en reposo).
    /// </summary>
    public void ForceSyncToLastKnown()
    {
        if (!firstTelemetryReceived || lastPositions == null || jointStateWriters == null)
            return;

        for (int i = 0; i < jointStateWriters.Length && i < lastPositions.Length; i++)
        {
            if (jointStateWriters[i] != null)
            {
                jointStateWriters[i].InterpolationEnabled = false;
                jointStateWriters[i].UnlockWriting();
                jointStateWriters[i].Write(lastPositions[i] * Mathf.Deg2Rad);
            }
        }
        OnJointPositionsUpdated?.Invoke((float[])lastPositions.Clone());
    }
}
