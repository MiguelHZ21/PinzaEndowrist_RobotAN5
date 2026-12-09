/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/

using System.Collections;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.UI;
using RosSharp.RosBridgeClient;

/// <summary>
/// Gestiona la grabación de posiciones ("Free Drive" o "Record"). 
/// Permite capturar las coordenadas actuales (articulares y cartesianas) 
/// y enviarlas luego al robot como una trayectoria continua.
/// </summary>
public class recordPanel : MonoBehaviour
{
    [Header("UI - Controles de Grabación")]
    public Button grabarButton;
    public Button enviarButton;
    public Button clearButton;
    public Button saveTxtButton;
    public Text grabarDisplay;

    [Header("UI - Control de Velocidad")]
    public Slider speedSlider;
    public InputField speedInputField;
    public Button increaseSpeedButton;
    public Button decreaseSpeedButton;

    [Header("Enlaces ROS 2")]
    public Ros2CommandSender ros2CommandSender;
    public JointPositionSubscriber jointPositionSubscriber;
    public CartesianPositionSubscriber cartesianPositionSubscriber;
    public EndoWristSubscriber endoWristSubscriber;

    [Header("Seguridad")]
    [Tooltip("Asigna aquí tu caja de texto para mostrar los avisos de seguridad.")]
    public Text safetyWarningText;

    // --- Estado Interno de Trayectoria ---
    private List<string> jointCommands = new List<string>();
    private List<float[]> jointPositionsList = new List<float[]>();
    private List<float[]> cartesianPositionsList = new List<float[]>();
    private List<float[]> endoWristPositionsList = new List<float[]>();
    private List<int> pointIndices = new List<int>();
    private List<float> speedList = new List<float>();
    private List<float> delayList = new List<float>();

    private float speed = 10f; // Velocidad inicial por defecto
    private int pointIndex = 1;
    private string savePath = "/home/miguel/Interfaz Unity AN5"; // TODO: Reemplazar con Application.dataPath

    // Variables internas
    private float[] jointPositions = new float[6];        // Posiciones articulares actuales
    private float[] lastJointPositions = new float[6];    // Última posición de articulaciones para evitar duplicados
    private float[] lastCartesianPositions = new float[6]; // Última posición cartesiana para evitar duplicados
    private float[] endoWristPositions = new float[4];    // Posiciones de la pinza actuales
    private float[] lastEndoWristPositions = new float[4]; // Última posición de pinza para evitar duplicados
    private bool isFirstPoint = true;             // Verificar si es el primer punto grabado
    void Start()
    {
        // Asignar listeners a los botones de la interfaz
        grabarButton.onClick.AddListener(GrabarPosicionActual); 
        enviarButton.onClick.AddListener(() => StartCoroutine(EnviarComandosConDelay())); 
        clearButton.onClick.AddListener(LimpiarComandos); 
        saveTxtButton.onClick.AddListener(GuardarEnTxt);

        try
        {
            DirectoryInfo parent = Directory.GetParent(Application.dataPath);
            if (parent != null && parent.Exists)
                savePath = parent.FullName;
        }
        catch { }

        // Configuración del Slider y el InputField para la velocidad
        if (speedSlider != null)
        {
            speedSlider.minValue = 1f;
            speedSlider.maxValue = 100f;
            speedSlider.wholeNumbers = true; // Asegurar que solo se manejen valores enteros
            speedSlider.value = speed;
            speedSlider.onValueChanged.AddListener(OnSpeedSliderChanged);
        }

        if (speedInputField != null)
        {
            speedInputField.text = speed.ToString();
            speedInputField.onEndEdit.AddListener(OnSpeedInputFieldChanged);
        }

        // Configurar eventos para los botones de aumentar y disminuir la velocidad
        if (increaseSpeedButton != null)
        {
            increaseSpeedButton.onClick.AddListener(IncreaseSpeedValue);
        }

        if (decreaseSpeedButton != null)
        {
            decreaseSpeedButton.onClick.AddListener(DecreaseSpeedValue);
        }

        // Iniciar la actualización de posiciones articulares por defecto
        if (jointPositionSubscriber != null)
        {
            jointPositionSubscriber.StartUpdating();
        }
        else
        {
            Debug.LogError("JointPositionSubscriber no está asignado en el Inspector.");
        }
    }

    // Método para grabar la posición actual del robot (físico) y la postura virtual del panel EndoWrist
    private void GrabarPosicionActual()
    {
        jointPositions = jointPositionSubscriber.GetLastKnownPositions();
        float[] cartesianPositions = cartesianPositionSubscriber.GetLastKnownCartesianPositions();
        // Leer las posiciones configuradas en el panel EndoWrist (sin forzar la pinza física)
        if (endoWristSubscriber != null)
            endoWristPositions = endoWristSubscriber.GetLastKnownPositions();

        if (isFirstPoint)
        {
            GuardarPunto(cartesianPositions);
            isFirstPoint = false;
        }
        else
        {
            bool haCambiado = false;
            for (int i = 0; i < jointPositions.Length; i++)
            {
                if (Mathf.Abs(jointPositions[i] - lastJointPositions[i]) > 0.01f ||
                    Mathf.Abs(cartesianPositions[i] - lastCartesianPositions[i]) > 0.1f)
                { haCambiado = true; break; }
            }

            // También permitir grabar si el usuario modificó la postura de la pinza en el panel EndoWrist
            if (!haCambiado && endoWristPositions != null)
            {
                for (int j = 0; j < endoWristPositions.Length; j++)
                {
                    if (Mathf.Abs(endoWristPositions[j] - lastEndoWristPositions[j]) > 0.1f)
                    {
                        haCambiado = true;
                        break;
                    }
                }
            }

            if (haCambiado)
            {
                // Verificación de seguridad centralizada (SafetyRobot)
                string safetyWarning;
                if (!SafetyRobot.CheckJointJump(jointPositions, lastJointPositions, out safetyWarning))
                {
                    Debug.LogWarning(safetyWarning);
                    if (safetyWarningText != null)
                        safetyWarningText.text = safetyWarning;
                    else if (grabarDisplay != null)
                        grabarDisplay.text = safetyWarning + "\n" + grabarDisplay.text; // fallback
                    return;
                }
                // Punto válido: limpiar aviso
                if (safetyWarningText != null)
                    safetyWarningText.text = string.Empty;
                GuardarPunto(cartesianPositions);
            }
            else
            {
                Debug.LogWarning("La posición no ha cambiado. No se grabará un nuevo punto.");
            }
        }
    }

    // Método para guardar la posición actual y actualizar la visualización
    private void GuardarPunto(float[] cartesianPositions)
    {
        // Crear y guardar el comando JNTPoint en la lista usando CultureInfo.InvariantCulture
        string jointCommand = string.Format(
            System.Globalization.CultureInfo.InvariantCulture,
            "JNTPoint({0},{1},{2},{3},{4},{5},{6})",
            pointIndex, jointPositions[0], jointPositions[1], jointPositions[2],
            jointPositions[3], jointPositions[4], jointPositions[5]);
        jointCommands.Add(jointCommand); 
        jointPositionsList.Add((float[])jointPositions.Clone()); // Guardar la posición articular actual en la lista
        pointIndices.Add(pointIndex);    
        speedList.Add(speed);            

        // Obtener el delay asociado al punto si el modo delay está activo
        float pointDelay = (DelayModeController.Instance != null)
            ? DelayModeController.Instance.GetDelayTime()
            : 0f;
        delayList.Add(pointDelay);       

        pointIndex++;                    

        // Actualizar el display de grabación recortado a 2 decimales
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        grabarDisplay.text += string.Format(
            inv,
            "P{0}: [{1:F2}, {2:F2}, {3:F2}, {4:F2}, {5:F2}, {6:F2}] | Vel:{7:F0} | Delay:{8:F2}s | Pinza:[{9:F2},{10:F2},{11:F2},{12:F2}]\n",
            pointIndex - 1,
            jointPositions[0], jointPositions[1], jointPositions[2],
            jointPositions[3], jointPositions[4], jointPositions[5],
            speed, pointDelay,
            endoWristPositions[0], endoWristPositions[1], endoWristPositions[2], endoWristPositions[3]);

        // Actualizar las últimas posiciones grabadas
        jointPositions.CopyTo(lastJointPositions, 0);
        cartesianPositions.CopyTo(lastCartesianPositions, 0);
        endoWristPositions.CopyTo(lastEndoWristPositions, 0);

        // Guardar la posición cartesiana actual en la lista
        cartesianPositionsList.Add((float[])cartesianPositions.Clone());
        endoWristPositionsList.Add((float[])endoWristPositions.Clone());

        Debug.Log($"[RECORD] Punto P{pointIndex - 1} grabado (Vel={speed:F0}, Delay={pointDelay:F2}s).");
    }

    public void AbortExecutionOnStop()
    {
        StopAllCoroutines();
        isSendingTrajectory = false;
        if (jointPositionSubscriber != null)
            jointPositionSubscriber.StartUpdating();
        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();
    }

    private bool isSendingTrajectory = false;

    // Escribe los puntos grabados en formato "articular" (J1..J6 en grados tal como se grabaron,
    // velocidad, delay y pinza). Main_node los ejecuta sin cinemática inversa.
    private bool EscribirArchivoArticular(string filePath, out string error)
    {
        error = null;
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        try
        {
            using (StreamWriter writer = new StreamWriter(filePath))
            {
                writer.WriteLine("articular");
                for (int i = 0; i < jointPositionsList.Count; i++)
                {
                    float[] q = jointPositionsList[i];
                    float[] pinza = (endoWristPositionsList.Count > i && endoWristPositionsList[i] != null)
                        ? endoWristPositionsList[i] : new float[4];
                    float vel = speedList.Count > i ? speedList[i] : 10f;
                    float del = delayList.Count > i ? delayList[i] : 0f;
                    writer.WriteLine(string.Format(inv,
                        "{0:F4},{1:F4},{2:F4},{3:F4},{4:F4},{5:F4},{6:F2},{7:F2},{8:F6},{9:F6},{10:F6},{11:F6}",
                        q[0], q[1], q[2], q[3], q[4], q[5], vel, del, pinza[0], pinza[1], pinza[2], pinza[3]));
                }
            }
            return true;
        }
        catch (System.Exception ex)
        {
            error = ex.Message;
            return false;
        }
    }

    // Envía los puntos grabados a Main_node (misma política que el panel Articular):
    // sin delay = spline continuo (solo alarmas); con delay = llegada ±2° con tiempo prudente.
    private IEnumerator EnviarComandosConDelay()
    {
        if (isSendingTrajectory)
        {
            Debug.LogWarning("[SEND RECORD] ⚠️ Ya hay una trayectoria en ejecución. Presiona STOP para cancelarla.");
            yield break;
        }
        if (jointPositionsList.Count == 0)
        {
            Debug.LogWarning("No hay comandos de articulaciones grabados para enviar.");
            yield break;
        }

        // Verificación de seguridad global antes de enviar (SafetyRobot)
        for (int i = 1; i < jointPositionsList.Count; i++)
        {
            string safetyWarning;
            if (!SafetyRobot.CheckJointJump(jointPositionsList[i], jointPositionsList[i - 1], out safetyWarning))
            {
                string errorMsg = $"⚠ BLOQUEO DE SEGURIDAD en P{i + 1}: {safetyWarning}";
                Debug.LogError(errorMsg);
                if (grabarDisplay != null) grabarDisplay.text = errorMsg;
                yield break;
            }
        }

        if (jointPositionSubscriber == null)
        {
            Debug.LogError("[SEND RECORD] ❌ JointPositionSubscriber no está asignado en el Inspector.");
            yield break;
        }
        if (ros2CommandSender == null)
        {
            Debug.LogError("[SEND RECORD] ❌ Ros2CommandSender no está asignado en el Inspector.");
            yield break;
        }

        string envioPath = Path.Combine(savePath, "Envio_Record.txt");
        string writeError;
        if (!EscribirArchivoArticular(envioPath, out writeError))
        {
            string msg = $"⚠ No se pudo preparar el envío: {writeError}";
            Debug.LogError($"[SEND RECORD] ❌ {msg}");
            if (safetyWarningText != null) safetyWarningText.text = msg;
            yield break;
        }

        int total = jointPositionsList.Count;
        Debug.Log($"[SEND RECORD] 🏁 Enviando {total} puntos grabados a Main_node...");
        if (safetyWarningText != null) safetyWarningText.text = string.Empty;

        isSendingTrajectory = true;
        jointPositionSubscriber.StartUpdating();
        bool ok = false;
        string detalle = "";
        yield return StartCoroutine(ros2CommandSender.RunTrajectoryFile(envioPath, "SEND RECORD",
            (exito, texto) => { ok = exito; detalle = texto; }));
        isSendingTrajectory = false;

        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();

        if (!ok)
        {
            // Se conservan los puntos grabados para poder reenviar.
            string abortMsg = $"⚠ Trayectoria no completada: {detalle}";
            Debug.LogError($"[SEND RECORD] ❌ {abortMsg}");
            if (safetyWarningText != null) safetyWarningText.text = abortMsg;
            yield break;
        }

        LimpiarTodo();
        Debug.Log($"[SEND RECORD] 🎉 Secuencia grabada completada ({total} puntos; {detalle}).");
    }

    // Método para limpiar todo después de enviar
    private void LimpiarTodo()
    {
        jointCommands.Clear();
        jointPositionsList.Clear();
        cartesianPositionsList.Clear();
        endoWristPositionsList.Clear();
        pointIndices.Clear();
        speedList.Clear();
        delayList.Clear();
        
        // Resetear índices y estado del primer punto
        pointIndex = 1;
        isFirstPoint = true;

        // Limpiar el grabarDisplay
        grabarDisplay.text = "";
    }

    // Método para eliminar (limpiar) el último comando/punto grabado
    private void LimpiarComandos()
    {
        if (jointCommands.Count > 0)
        {
            // Eliminar el último elemento de cada lista asociada al punto
            jointCommands.RemoveAt(jointCommands.Count - 1);
            jointPositionsList.RemoveAt(jointPositionsList.Count - 1);
            cartesianPositionsList.RemoveAt(cartesianPositionsList.Count - 1);
            endoWristPositionsList.RemoveAt(endoWristPositionsList.Count - 1);
            pointIndices.RemoveAt(pointIndices.Count - 1);
            speedList.RemoveAt(speedList.Count - 1);
            delayList.RemoveAt(delayList.Count - 1);

            // Decrementar el índice de puntos
            pointIndex--;

            // Si ya no hay puntos grabados, reiniciar indicador y limpiar el display
            if (jointCommands.Count == 0)
            {
                isFirstPoint = true;
                grabarDisplay.text = "";
            }
            else
            {
                // Restaurar las últimas posiciones grabadas al nuevo último punto de la lista
                int lastIdx = jointPositionsList.Count - 1;
                jointPositionsList[lastIdx].CopyTo(lastJointPositions, 0);
                cartesianPositionsList[lastIdx].CopyTo(lastCartesianPositions, 0);
                endoWristPositionsList[lastIdx].CopyTo(lastEndoWristPositions, 0);

                // Actualizar el display: se elimina la última línea agregada
                string[] lines = grabarDisplay.text.Split(new[] { '\n' }, System.StringSplitOptions.None);
                if (lines.Length > 0)
                {
                    List<string> listLines = new List<string>(lines);

                    // Quitar líneas vacías finales (si las hubiera)
                    while (listLines.Count > 0 && string.IsNullOrEmpty(listLines[listLines.Count - 1]))
                    {
                        listLines.RemoveAt(listLines.Count - 1);
                    }

                    // Remover la última línea real de texto
                    if (listLines.Count > 0)
                    {
                        listLines.RemoveAt(listLines.Count - 1);
                    }

                    // IMPORTANTE: si aún queda texto, forzamos un salto de línea al final
                    if (listLines.Count > 0)
                    {
                        grabarDisplay.text = string.Join("\n", listLines) + "\n";
                    }
                    else
                    {
                        grabarDisplay.text = "";
                    }
                }
            }
            Debug.Log("Último punto eliminado.");
        }
        else
        {
            Debug.LogWarning("No hay puntos para eliminar.");
        }
    }

    // Evento cuando se cambia el valor del slider de velocidad
    private void OnSpeedSliderChanged(float value)
    {
        speed = Mathf.Round(value); // Aproximar la velocidad al entero más cercano
        speedSlider.value = speed; // Asegurar que el slider muestra el valor redondeado
        if (speedInputField != null)
        {
            speedInputField.text = speed.ToString(); // Actualizar el valor en el input field
        }
        Debug.Log($"Velocidad ajustada a: {speed}");
    }

    // Evento cuando se cambia el valor en el InputField de velocidad
    private void OnSpeedInputFieldChanged(string value)
    {
        if (float.TryParse(value, out float newSpeed))
        {
            newSpeed = Mathf.Round(newSpeed); // Aproximar al entero más cercano
            newSpeed = Mathf.Clamp(newSpeed, speedSlider.minValue, speedSlider.maxValue); // Limitar la velocidad al rango permitido
            speed = newSpeed; // Actualizar la velocidad
            speedSlider.value = newSpeed; // Asegurar que el slider se actualice
            Debug.Log($"Velocidad configurada manualmente a: {speed}");
        }
        else
        {
            speedInputField.text = speed.ToString(); // Si el valor ingresado no es válido, restaurar el anterior
            Debug.LogWarning("Entrada inválida para la velocidad. Se restauró el valor anterior.");
        }
    }

    // Método para aumentar la velocidad en 1 unidad
    private void IncreaseSpeedValue()
    {
        speed = Mathf.Clamp(speed + 1f, speedSlider.minValue, speedSlider.maxValue);
        speedSlider.value = speed;
        if (speedInputField != null)
        {
            speedInputField.text = speed.ToString();
        }
        Debug.Log($"Velocidad incrementada a: {speed}");
    }

    // Método para disminuir la velocidad en 1 unidad
    private void DecreaseSpeedValue()
    {
        speed = Mathf.Clamp(speed - 1f, speedSlider.minValue, speedSlider.maxValue);
        speedSlider.value = speed;
        if (speedInputField != null)
        {
            speedInputField.text = speed.ToString();
        }
        Debug.Log($"Velocidad decrementada a: {speed}");
    }

    // Guarda los puntos grabados en RecordPoints.txt (formato articular: juntas en grados)
    private void GuardarEnTxt()
    {
        string filePath = Path.Combine(savePath, "RecordPoints.txt");
        string error;
        if (EscribirArchivoArticular(filePath, out error))
            Debug.Log($"Archivo guardado en: {filePath} (articular: juntas en grados)");
        else
            Debug.LogError($"[RECORD] ❌ No se pudo guardar {filePath}: {error}");
    }
}
