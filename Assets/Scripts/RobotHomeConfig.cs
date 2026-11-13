/*******************
Autores:    Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/

using UnityEngine;

/// <summary>
/// Configuración centralizada de la Posición Inicial por Defecto (Home) para el Robot AN5 (FR5).
/// Define la postura de inicio tanto en espacio articular como cartesiano, garantizando que
/// la interfaz nunca inicie en ceros o con campos vacíos.
/// 
/// Es accesible como Singleton (RobotHomeConfig.Instance) y configurable desde el Inspector de Unity.
/// </summary>
public class RobotHomeConfig : MonoBehaviour
{
    private static RobotHomeConfig _instance;
    public static RobotHomeConfig Instance
    {
        get
        {
            if (_instance == null)
            {
                _instance = FindObjectOfType<RobotHomeConfig>();
            }
            return _instance;
        }
    }

    [Header("=== POSICIÓN ARTICULAR HOME (GRADOS) ===")]
    [Tooltip("Ángulo Joint 1 (grados)")]
    public float joint1 = 0f;
    [Tooltip("Ángulo Joint 2 (grados)")]
    public float joint2 = -120f;
    [Tooltip("Ángulo Joint 3 (grados)")]
    public float joint3 = 120f;
    [Tooltip("Ángulo Joint 4 (grados)")]
    public float joint4 = -120f;
    [Tooltip("Ángulo Joint 5 (grados)")]
    public float joint5 = -90f;
    [Tooltip("Ángulo Joint 6 (grados)")]
    public float joint6 = 0f;

    [Header("=== POSICIÓN CARTESIANA HOME (MM Y GRADOS) ===")]
    [Tooltip("Coordenada X (mm)")]
    public float posX = -499.33f;
    [Tooltip("Coordenada Y (mm)")]
    public float posY = -102.00f;
    [Tooltip("Coordenada Z (mm)")]
    public float posZ = 175.29f;
    [Tooltip("Orientación Rx (grados)")]
    public float oriRx = -150.00f;
    [Tooltip("Orientación Ry (grados)")]
    public float oriRy = 0.00f;
    [Tooltip("Orientación Rz (grados)")]
    public float oriRz = 90.00f;

    [Header("=== VELOCIDAD POR DEFECTO ===")]
    [Range(1f, 100f)]
    public float defaultSpeed = 10f;

    // Valores estáticos de fábrica (respaldo absoluto)
    public static readonly float[] DefaultJoints = new float[] { 0f, -120f, 120f, -120f, -90f, 0f };
    public static readonly float[] DefaultCartesian = new float[] { -499.33f, -102.00f, 175.29f, -150.00f, 0.00f, 90.00f };

    void Awake()
    {
        if (_instance == null)
        {
            _instance = this;
        }
        else if (_instance != this)
        {
            Destroy(this);
        }
    }

    /// <summary>
    /// Devuelve los 6 ángulos articulares configurados [J1..J6] en grados.
    /// </summary>
    public float[] GetHomeJoints()
    {
        return new float[] { joint1, joint2, joint3, joint4, joint5, joint6 };
    }

    /// <summary>
    /// Devuelve las 6 coordenadas cartesianas configuradas [X, Y, Z, Rx, Ry, Rz].
    /// </summary>
    public float[] GetHomeCartesian()
    {
        return new float[] { posX, posY, posZ, oriRx, oriRy, oriRz };
    }

    /// <summary>
    /// Acceso estático seguro a los ángulos articulares Home.
    /// Si existe una instancia activa en escena, toma sus valores; de lo contrario usa los valores por defecto.
    /// </summary>
    public static float[] GetConfiguredHomeJoints()
    {
        if (Instance != null)
            return Instance.GetHomeJoints();
        return (float[])DefaultJoints.Clone();
    }

    /// <summary>
    /// Acceso estático seguro a las coordenadas cartesianas Home.
    /// Si existe una instancia activa en escena, toma sus valores; de lo contrario usa los valores por defecto.
    /// </summary>
    public static float[] GetConfiguredHomeCartesian()
    {
        if (Instance != null)
            return Instance.GetHomeCartesian();
        return (float[])DefaultCartesian.Clone();
    }

    [ContextMenu("Restablecer a Valores por Defecto")]
    public void ResetToFactoryDefaults()
    {
        joint1 = DefaultJoints[0];
        joint2 = DefaultJoints[1];
        joint3 = DefaultJoints[2];
        joint4 = DefaultJoints[3];
        joint5 = DefaultJoints[4];
        joint6 = DefaultJoints[5];

        posX = DefaultCartesian[0];
        posY = DefaultCartesian[1];
        posZ = DefaultCartesian[2];
        oriRx = DefaultCartesian[3];
        oriRy = DefaultCartesian[4];
        oriRz = DefaultCartesian[5];

        defaultSpeed = 10f;
        Debug.Log("[RobotHomeConfig] Valores restablecidos a configuración por defecto.");
    }
}

