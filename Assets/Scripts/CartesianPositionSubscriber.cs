/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/
using UnityEngine;
using RosSharp.RosBridgeClient;
using RosString = RosSharp.RosBridgeClient.MessageTypes.Std.String;

/// <summary>
/// Suscriptor para /current_cartesian_position, que recibe x,y,z,rx,ry,rz
/// y guarda la última posición en un array float[6]. Además, activa o desactiva
/// la señal de interpolación según se pause o reanude la lectura del tópico.
/// </summary>
public class CartesianPositionSubscriber : UnitySubscriber<RosString>
{
    [Header("Estado Interno")]
    private bool isUpdating = true;
    private bool hasReceivedTelemetry = false;
    
    /// <summary>
    /// Indica si la interpolación debe estar activada. Cuando isUpdating es false,
    /// se activa la interpolación; cuando se reanuda, se desactiva.
    /// </summary>
    public bool InterpolationEnabled { get; private set; } = false;

    /// <summary>Última posición cartesiana [x, y, z, rx, ry, rz]. Inicializada con Home.</summary>
    private float[] lastCartesianPositions = (float[])RobotHomeConfig.DefaultCartesian.Clone();

    protected override void Start()
    {
        lastCartesianPositions = RobotHomeConfig.GetConfiguredHomeCartesian();

        // Configurar el tópico ANTES de base.Start() para evitar condición de carrera en el hilo de suscripción
        Topic = "/current_cartesian_position";
        base.Start();
    }
    /// Se ejecuta cada vez que llega un mensaje del tópico.
    /// Se parsean los valores y se actualiza la posición interna.
    protected override void ReceiveMessage(RosString message)
    {
        if (!isUpdating)
            return;

        string[] parts = message.data.Split(',');
        if (parts.Length != 6)
            return;

        float[] positions = new float[6];
        for (int i = 0; i < 6; i++)
        {
            if (float.TryParse(parts[i], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float val))
            {
                positions[i] = Mathf.Round(val * 100f) / 100f;
            }
            else
            {
                return;
            }
        }
        lastCartesianPositions = positions;
        hasReceivedTelemetry = true;
    }
    /// Devuelve una copia de la última posición conocida.
    public float[] GetLastKnownCartesianPositions()
    {
        return (float[])lastCartesianPositions.Clone();
    }

    /// <summary>Indica si ya se ha recibido al menos una lectura válida de telemetría desde ROS.</summary>
    public bool HasReceivedTelemetry()
    {
        return hasReceivedTelemetry;
    }

    /// Detiene la actualización de mensajes y activa la interpolación.
    public void StopUpdating()
    {
        isUpdating = false;
        InterpolationEnabled = true;
    }

    /// Reanuda la actualización de mensajes y desactiva la interpolación.
    public void StartUpdating()
    {
        isUpdating = true;
        InterpolationEnabled = false;
    }
}
