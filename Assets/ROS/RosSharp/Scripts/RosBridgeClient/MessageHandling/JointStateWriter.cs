/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/

using UnityEngine;
using RosSharp.Urdf;
using System.Collections;

public class JointStateWriter : MonoBehaviour
{
    // Nombre de la articulación (por ejemplo, "j1_Link", "j2_Link", etc.)
    [Header("Nombre de la articulación (ej. j1_Link, j2_Link, etc.)")]
    public string JointName;

    // Configuración de interpolación: duración en segundos para interpolar entre la posición actual y el ángulo objetivo.
    [Header("Interpolación")]
    [Tooltip("Tiempo (en segundos) para interpolar entre la posición actual y el ángulo objetivo.")]
    public float lerpDuration = 1.0f;

    // Propiedad que permite activar o desactivar la interpolación.
    public bool InterpolationEnabled { get; set; } = false;

    // --- Variables internas ---
    // Referencia al componente UrdfJoint, utilizado para actualizar la rotación en el URDF.
    private UrdfJoint urdfJoint;
    // Almacena la rotación inicial del objeto (offset base) obtenido en Start().
    private Vector3 initialRotation;
    // Nuevo estado recibido (en radianes para el robot FR5, en grados para la pinza EndoWrist).
    private float newState;
    // Indica si se ha recibido un nuevo estado que requiere actualización.
    private bool isNewStateReceived = false;
    // Referencia a la coroutine de interpolación en ejecución, si existe.
    private Coroutine interpolationCoroutine = null;
    // Almacena el ángulo actual (en grados) de la articulación.
    private float currentAngle;
    // Almacena el último ángulo comandado en grados reales del robot (sin inversión de eje visual de Unity).
    private float lastCommandedDegrees = 0f;
    private bool hasCommandedState = false;
    // Bloquea nuevas actualizaciones mientras se está realizando una interpolación.
    private bool lockUpdates = false;

    public bool HasCommandedState => hasCommandedState;
    public float GetCommandedDegrees() => lastCommandedDegrees;

    // Método de inicialización del componente.
    private void Start()
    {
        // Se obtiene el componente UrdfJoint del GameObject (opcional, para robots URDF)
        urdfJoint = GetComponent<UrdfJoint>();
        if (string.IsNullOrEmpty(JointName) && urdfJoint != null)
        {
            JointName = urdfJoint.JointName;
        }

        // Se almacena la rotación inicial del objeto (usando directamente el transform)
        initialRotation = transform.localEulerAngles;
        // Se obtiene el ángulo actual de la articulación basado en la transformación.
        currentAngle = GetCurrentAngleFromTransform();
    }

    // Se ejecuta en cada frame.
    private void Update()
    {
        // Si se ha recibido un nuevo estado...
        if (isNewStateReceived)
        {
            // ... y la interpolación está habilitada, se inicia la coroutine de interpolación si no está ya en ejecución.
            if (InterpolationEnabled)
            {
                if (interpolationCoroutine == null)
                    interpolationCoroutine = StartCoroutine(InterpolateRotation());
            }
            // Si la interpolación no está activada, se aplica la rotación objetivo de forma inmediata.
            else
            {
                ApplyTargetRotation();
            }
            // Se reinicia la bandera para indicar que el nuevo estado ya fue procesado.
            isNewStateReceived = false;
        }
    }

    // Recibe el nuevo estado para la articulación.
    // Para el robot FR5 (j1-j6): el valor llega en RADIANES.
    // Para la pinza EndoWrist: el valor llega en GRADOS.
    // Si la escritura está bloqueada o ya se está interpolando, se ignoran nuevos valores.
    public void Write(float state)
    {
        if (lockUpdates)
            return; // Si las actualizaciones están bloqueadas, se ignora el nuevo valor.
        if (InterpolationEnabled && interpolationCoroutine != null)
            return; // Si ya se está interpolando, se ignora el nuevo estado.

        // Se asigna el nuevo estado y se marca que se recibió un nuevo valor.
        newState = state;
        lastCommandedDegrees = IsEndoWrist() ? state : state * Mathf.Rad2Deg;
        hasCommandedState = true;
        if (IsEndoWrist())
        {
            currentAngle = state;
        }
        isNewStateReceived = true;
    }

    // Devuelve true si esta articulación pertenece a la pinza (EndoWrist).
    // Las articulaciones de la pinza manejan sus valores en GRADOS,
    // mientras que las del robot FR5 (j1-j6) los manejan en RADIANES.
    private bool IsEndoWrist()
    {
        switch (JointName)
        {
            case "Endo_eje":
            case "Endo_muneca":
            case "Endo_mandibula_dx":
            case "Endo_mandibula_sx":
                return true;
            default:
                return false;
        }
    }

    // Permite desbloquear la escritura para aceptar nuevas actualizaciones (por ejemplo, al presionar "Send").
    public void UnlockWriting()
    {
        lockUpdates = false;
    }

    // Coroutine que interpola la rotación desde la posición actual hasta la posición objetivo.
    private IEnumerator InterpolateRotation()
    {
        // Para EndoWrist: el valor ya viene en grados, solo invertir el eje.
        // Para FR5 (j1-j6): convertir de radianes a grados e invertir.
        float targetValue = IsEndoWrist()
            ? newState * -1f
            : newState * Mathf.Rad2Deg * -1f;
        // Se inicia la rotación objetivo utilizando la rotación inicial como base.
        Vector3 targetRotation = initialRotation;

        // Determina la rotación objetivo según el nombre de la articulación.
        switch (JointName)
        {
            case "j1_Link":
                // Offset visual de -90° para que J1 = -90° (Home cinemático) apunte hacia la mesa de trabajo en Unity
                targetRotation.x = 0;
                targetRotation.y = targetValue - 90f;
                targetRotation.z = 0;
                break;
            case "j2_Link":
                targetRotation.x = targetValue;
                targetRotation.y = 0;
                targetRotation.z = -90;
                break;
            case "j3_Link":
                targetRotation.x = 0;
                targetRotation.y = targetValue;
                targetRotation.z = 0;
                break;
            case "j4_Link":
                targetRotation.x = initialRotation.x;
                targetRotation.y = targetValue;
                targetRotation.z = initialRotation.z;
                break;
            case "j5_Link":
                targetRotation.x = targetValue;
                targetRotation.y = 0;
                targetRotation.z = -90;
                break;
            case "j6_Link":
                targetRotation.x = targetValue;
                targetRotation.y = 0;
                targetRotation.z = 90;
                break;
            // --- Pinza (EndoWrist) ---
            case "Endo_eje": // Rota en eje X
                targetRotation.x = targetValue;
                targetRotation.y = initialRotation.y;
                targetRotation.z = initialRotation.z;
                break;
            case "Endo_muneca": // Rota en eje Z
                targetRotation.x = initialRotation.x;
                targetRotation.y = initialRotation.y;
                targetRotation.z = targetValue;
                break;
            case "Endo_mandibula_dx": // Rota en eje Z (sentido invertido: valor + abre la mandíbula)
                // Convención única (caracterización de la pinza física, matriz M y generador):
                // abierta = (+a, +a), cerrada = (0, 0). El modelo 3D de las mandíbulas tiene el
                // sentido contrario, por eso aquí se invierte (verificado en Unity el 2026-11-29).
                targetRotation.x = initialRotation.x;
                targetRotation.y = initialRotation.y;
                targetRotation.z = targetValue * -1f;
                break;
            case "Endo_mandibula_sx": // Rota en eje Z (valor + abre la mandíbula, ver Endo_mandibula_dx)
                targetRotation.x = initialRotation.x;
                targetRotation.y = initialRotation.y;
                targetRotation.z = targetValue;
                break;
            default:
                yield break; // Si no coincide con ningún caso, se sale de la coroutine.
        }

        // Normaliza los ángulos de la rotación objetivo para mantenerlos en el rango [-180, 180].
        targetRotation.x = NormalizeAngle(targetRotation.x);
        targetRotation.y = NormalizeAngle(targetRotation.y);
        targetRotation.z = NormalizeAngle(targetRotation.z);

        // Obtiene la rotación actual y la normaliza.
        Vector3 startRotation = transform.localEulerAngles;
        startRotation.x = NormalizeAngle(startRotation.x);
        startRotation.y = NormalizeAngle(startRotation.y);
        startRotation.z = NormalizeAngle(startRotation.z);

        // Forzar valores fijos en la rotación de inicio según el nombre de la articulación.
        if (JointName == "j2_Link")
        {
            startRotation.y = 0;
            startRotation.z = -90;
        }
        else if (JointName == "j4_Link")
        {
            startRotation.x = initialRotation.x;
            startRotation.z = initialRotation.z;
        }
        else if (JointName == "j5_Link")
        {
            startRotation.y = 0;
            startRotation.z = -90;
        }
        else if (JointName == "j6_Link")
        {
            startRotation.y = 0;
            startRotation.z = 90;
        }
        // Pinza: mantener ejes fijos según la articulación
        else if (JointName == "Endo_eje")
        {
            startRotation.y = initialRotation.y;
            startRotation.z = initialRotation.z;
        }
        else if (JointName == "Endo_muneca" || JointName == "Endo_mandibula_dx" || JointName == "Endo_mandibula_sx")
        {
            startRotation.x = initialRotation.x;
            startRotation.y = initialRotation.y;
        }

        // Interpola gradualmente desde la rotación de inicio hasta la rotación objetivo durante 'lerpDuration' segundos.
        float elapsed = 0f;
        while (elapsed < lerpDuration)
        {
            elapsed += Time.deltaTime;
            // Calcula el factor de interpolación (valor entre 0 y 1).
            float t = Mathf.Clamp01(elapsed / lerpDuration);
            // Calcula la nueva rotación para cada eje utilizando DeltaAngle para obtener la diferencia angular correcta.
            Vector3 newRot = new Vector3(
                startRotation.x + Mathf.DeltaAngle(startRotation.x, targetRotation.x) * t,
                startRotation.y + Mathf.DeltaAngle(startRotation.y, targetRotation.y) * t,
                startRotation.z + Mathf.DeltaAngle(startRotation.z, targetRotation.z) * t
            );
            // Aplica la nueva rotación al objeto.
            transform.localEulerAngles = newRot;
            yield return null; // Espera al siguiente frame.
        }
        // Asegura que la rotación final sea exactamente la rotación objetivo.
        transform.localEulerAngles = targetRotation;
        // Actualiza el ángulo actual con el valor objetivo (en grados para EndoWrist).
        currentAngle = IsEndoWrist() ? newState : targetValue;
        // Reinicia la referencia a la coroutine.
        interpolationCoroutine = null;
        // Libera el bloqueo de actualizaciones.
        lockUpdates = false;
        // Desactiva la interpolación.
        InterpolationEnabled = false;
    }

    // Aplica inmediatamente la rotación objetivo sin realizar interpolación.
    // Se respetan ciertos ejes fijos para algunas articulaciones (por ejemplo, j4_Link, j5_Link y j6_Link).
    private void ApplyTargetRotation()
    {
        // Para EndoWrist: el valor ya viene en grados, solo invertir el eje.
        // Para FR5 (j1-j6): convertir de radianes a grados e invertir.
        float targetValue = IsEndoWrist()
            ? newState * -1f
            : newState * Mathf.Rad2Deg * -1f;
        // Inicializa la rotación objetivo usando la rotación inicial.
        Vector3 targetRotation = initialRotation;
        // Determina la rotación objetivo según el nombre de la articulación.
        switch (JointName)
        {
            case "j1_Link":
                // Offset visual de -90° para que J1 = -90° (Home cinemático) apunte hacia la mesa de trabajo en Unity
                targetRotation.x = 0;
                targetRotation.y = targetValue - 90f;
                targetRotation.z = 0;
                break;
            case "j2_Link":
                targetRotation.x = targetValue;
                targetRotation.y = 0;
                targetRotation.z = -90;
                break;
            case "j3_Link":
                targetRotation.x = 0;
                targetRotation.y = targetValue;
                targetRotation.z = 0;
                break;
            case "j4_Link":
                targetRotation.x = initialRotation.x;
                targetRotation.y = targetValue;
                targetRotation.z = initialRotation.z;
                break;
            case "j5_Link":
                targetRotation.x = targetValue;
                targetRotation.y = 0;
                targetRotation.z = -90;
                break;
            case "j6_Link":
                targetRotation.x = targetValue;
                targetRotation.y = 0;
                targetRotation.z = 90;
                break;
            // --- Pinza (EndoWrist) ---
            case "Endo_eje": // Rota en eje X
                targetRotation.x = targetValue;
                targetRotation.y = initialRotation.y;
                targetRotation.z = initialRotation.z;
                break;
            case "Endo_muneca": // Rota en eje Z
                targetRotation.x = initialRotation.x;
                targetRotation.y = initialRotation.y;
                targetRotation.z = targetValue;
                break;
            case "Endo_mandibula_dx": // Rota en eje Z (sentido invertido: valor + abre la mandíbula)
                // Convención única (caracterización de la pinza física, matriz M y generador):
                // abierta = (+a, +a), cerrada = (0, 0). El modelo 3D de las mandíbulas tiene el
                // sentido contrario, por eso aquí se invierte (verificado en Unity el 2026-11-29).
                targetRotation.x = initialRotation.x;
                targetRotation.y = initialRotation.y;
                targetRotation.z = targetValue * -1f;
                break;
            case "Endo_mandibula_sx": // Rota en eje Z (valor + abre la mandíbula, ver Endo_mandibula_dx)
                targetRotation.x = initialRotation.x;
                targetRotation.y = initialRotation.y;
                targetRotation.z = targetValue;
                break;
            default:
                return; // Si el nombre de la articulación no coincide, no se aplica ningún cambio.
        }
        // Normaliza los ángulos de la rotación objetivo.
        targetRotation.x = NormalizeAngle(targetRotation.x);
        targetRotation.y = NormalizeAngle(targetRotation.y);
        targetRotation.z = NormalizeAngle(targetRotation.z);
        // Aplica la rotación objetivo directamente al objeto.
        transform.localEulerAngles = targetRotation;
        // Actualiza el ángulo actual con el valor objetivo (en grados para EndoWrist).
        currentAngle = IsEndoWrist() ? newState : targetValue;
    }

    // Obtiene el ángulo actual de la articulación a partir de la transformación.
    // Para ciertas articulaciones se devuelve el ángulo del eje Y, para otras el del eje X.
    private float GetCurrentAngleFromTransform()
    {
        Vector3 rot = transform.localEulerAngles;
        switch (JointName)
        {
            case "j1_Link":
            case "j3_Link":
            case "j4_Link":
                return rot.y;
            case "j2_Link":
            case "j5_Link":
            case "j6_Link":
                return rot.x;
            // Eje del EndoWrist rota en X
            case "Endo_eje":
                return rot.x;
            // Muñeca y mandíbulas del EndoWrist rotan en Z
            case "Endo_muneca":
            case "Endo_mandibula_dx":
            case "Endo_mandibula_sx":
                return rot.z;
            default:
                return 0f;
        }
    }

    // Normaliza un ángulo para que se encuentre en el rango [-180, 180].
    private float NormalizeAngle(float angle)
    {
        angle = Mathf.Repeat(angle, 360f);
        if (angle > 180f)
            angle -= 360f;
        return angle;
    }

    // Devuelve el ángulo actual del transform en Unity, normalizado [-180, 180]
    // Para la pinza (EndoWrist): devuelve directamente el valor en grados de currentAngle
    //   para evitar distorsiones del eje Euler de Unity (ej. 180 - x) o gimballing.
    // Para el robot FR5 (j1-j6): usa HingeJoint si existe, sino transform.
    public float GetCurrentUnityAngle()
    {
        if (IsEndoWrist())
        {
            return NormalizeAngle(currentAngle);
        }

        HingeJoint hinge = GetComponent<HingeJoint>();
        if (hinge != null)
        {
            return NormalizeAngle(hinge.angle);
        }

        Vector3 rot = transform.localEulerAngles;
        float rawAngle;

        switch (JointName)
        {
            case "j1_Link":
            case "j3_Link":
            case "j4_Link":
                rawAngle = rot.y;
                break;
            case "j2_Link":
            case "j5_Link":
            case "j6_Link":
                rawAngle = rot.x;
                break;
            default:
                rawAngle = 0f;
                break;
        }

        return NormalizeAngle(rawAngle);
    }
}
