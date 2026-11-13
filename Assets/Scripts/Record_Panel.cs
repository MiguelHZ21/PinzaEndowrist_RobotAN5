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
        float pointDelay = 0f;
        if (DelayModeController.Instance != null && DelayModeController.Instance.IsDelayModeActive())
        {
            pointDelay = DelayModeController.Instance.GetDelayTime();
        }
        delayList.Add(pointDelay);       

        pointIndex++;                    

        // Actualizar el display de grabación con la información del nuevo punto
        grabarDisplay.text += $"P {pointIndex - 1}: " +
                              $" {jointPositions[0]},  {jointPositions[1]},  {jointPositions[2]}, " +
                              $" {jointPositions[3]},  {jointPositions[4]},  {jointPositions[5]}, Speed: {speed}" +
                              $", Pinza: [{endoWristPositions[0]:F2}, {endoWristPositions[1]:F2}, {endoWristPositions[2]:F2}, {endoWristPositions[3]:F2}]";

        // Mostrar el delay si el modo delay está activo
        if (DelayModeController.Instance != null && DelayModeController.Instance.IsDelayModeActive())
        {
            grabarDisplay.text += $", Delay: {pointDelay}s";
        }

        // Añadimos el salto de línea al final de este nuevo punto
        grabarDisplay.text += "\n"; 

        // Actualizar las últimas posiciones grabadas
        jointPositions.CopyTo(lastJointPositions, 0);
        cartesianPositions.CopyTo(lastCartesianPositions, 0);
        endoWristPositions.CopyTo(lastEndoWristPositions, 0);

        // Guardar la posición cartesiana actual en la lista
        cartesianPositionsList.Add((float[])cartesianPositions.Clone());
        endoWristPositionsList.Add((float[])endoWristPositions.Clone());

        Debug.Log($"Posición cartesiana añadida a la lista: {string.Join(",", cartesianPositions)}");
    }

    // Corrutina para enviar los comandos grabados con delay basado en la posición alcanzada
    private IEnumerator EnviarComandosConDelay()
    {
        if (jointCommands.Count == 0)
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

        // Asegurar que jointPositionSubscriber está actualizando
        if (jointPositionSubscriber != null)
        {
            jointPositionSubscriber.StartUpdating();
        }
        else
        {
            Debug.LogError("[SEND RECORD] ❌ JointPositionSubscriber no está asignado en el Inspector.");
            yield break;
        }

        if (ros2CommandSender == null)
        {
            Debug.LogError("[SEND RECORD] ❌ Ros2CommandSender no está asignado en el Inspector.");
            yield break;
        }

        bool isDelayMode = DelayModeController.Instance != null && DelayModeController.Instance.IsDelayModeActive();
        Debug.Log($"[SEND RECORD] 🏁 Iniciando envío de {jointCommands.Count} puntos grabados al robot y servos (Modo: {(isDelayMode ? "Paso a paso con Delay / MoveJ" : "Continuo / SplinePTP")})...");

        // Enviar los comandos de preparación antes de los JNTPoint()
        Debug.Log("[SEND RECORD] ⚙️ Enviando comandos de inicialización al robot físico (DragTeachSwitch(0), StopMotion, ResetAllError, StartJOG)...");
        ros2CommandSender.SendCommand("DragTeachSwitch(0)");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("StopMotion()");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("ResetAllError()");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("StartJOG(0,6,0,100)");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("StartJOG(0,6,1,100)");
        yield return new WaitForSeconds(0.05f);

        // Añadir un delay mínimo antes de enviar el primer comando
        yield return new WaitForSeconds(2f);

        int batchSize = 5;
        int numBatches = Mathf.CeilToInt(jointCommands.Count / (float)batchSize);

        for (int batch = 0; batch < numBatches; batch++)
        {
            int startIdx = batch * batchSize;
            int endIdx = Mathf.Min(startIdx + batchSize, jointCommands.Count);

            Debug.Log($"[SEND RECORD] 📦 Enviando lote {batch + 1}/{numBatches} (puntos {startIdx + 1} al {endIdx})...");

            // Enviar los comandos JNTPoint() para definir los puntos articulares en el lote actual
            for (int i = startIdx; i < endIdx; i++)
            {
                int localIndex = (i - startIdx) + 1; // Índice local de 1 a batchSize

                // Modificar el comando JNTPoint para usar el localIndex
                string jointCommand = jointCommands[i];
                string modifiedJointCommand = jointCommand.Replace($"JNTPoint({pointIndices[i]}", $"JNTPoint({localIndex}");

                ros2CommandSender.SendCommand(modifiedJointCommand);
                yield return new WaitForSeconds(0.05f); // Pequeño delay entre comandos
            }

            // Verificar si el modo delay está activo
            if (isDelayMode)
            {
                // Modo con delay
                for (int i = startIdx; i < endIdx; i++)
                {
                    int localIndex = (i - startIdx) + 1;
                    float currentSpeed = speedList[i];
                    string moveCommand = string.Format(
                        System.Globalization.CultureInfo.InvariantCulture,
                        "MoveJ(JNT{0},{1})", localIndex, currentSpeed);

                    ros2CommandSender.SendCommand(moveCommand);

                    // Publicar posición de la pinza sincronizada con el movimiento de este punto
                    if (endoWristPositionsList.Count > i)
                        ros2CommandSender.SendEndoWristCommand(endoWristPositionsList[i]);

                    // Esperar hasta que el robot alcance la posición objetivo
                    float[] targetJointPositions = jointPositionsList[i];
                    jointPositionSubscriber.StartUpdating();
                    yield return StartCoroutine(WaitForRobotToReachPosition(targetJointPositions, 1f)); // Tolerancia de ±1 grado

                    // Esperar el delay específico del punto
                    float pointDelay = delayList[i];

                    // Excepción para el primer punto si el delay es 0
                    if (i == 0 && pointDelay == 0)
                    {
                        pointDelay = 1f; // Delay por defecto de 1 segundo
                    }

                    Debug.Log($"[SEND RECORD] Setpoint JNT{localIndex} alcanzado. Delay configurado: {pointDelay:F1}s.");
                    yield return new WaitForSeconds(pointDelay);
                }
            }
            else
            {
                // Modo sin delay
                ros2CommandSender.SendCommand("SplineStart()");
                yield return new WaitForSeconds(0.05f);

                // Enviar los comandos SplinePTP para cada punto añadido con su velocidad específica
                for (int i = startIdx; i < endIdx; i++)
                {
                    int localIndex = (i - startIdx) + 1;
                    float currentSpeed = speedList[i];
                    string splineCommand = string.Format(
                        System.Globalization.CultureInfo.InvariantCulture,
                        "SplinePTP(JNT{0},{1})", localIndex, currentSpeed);
                    ros2CommandSender.SendCommand(splineCommand);

                    // Publicar posición de la pinza sincronizada con el movimiento de este punto
                    if (endoWristPositionsList.Count > i)
                        ros2CommandSender.SendEndoWristCommand(endoWristPositionsList[i]);

                    yield return new WaitForSeconds(0.05f); // Pequeño delay entre comandos
                }

                // Enviar el comando SplineEnd
                ros2CommandSender.SendCommand("SplineEnd()");
            }

            Debug.Log($"[SEND RECORD] ✅ Lote {batch + 1}/{numBatches} ejecutado exitosamente.");
            yield return new WaitForSeconds(0.1f);
        }

        int totalSent = jointCommands.Count;

        // Reactivar suscripción de pinza tras finalizar el envío
        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();

        // Limpieza de todos los vectores y el texto tras el envío
        LimpiarTodo();

        Debug.Log($"[SEND RECORD] 🎉 Secuencia grabada completada exitosamente ({totalSent} puntos ejecutados).");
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

    // Corrutina para esperar a que el robot alcance la posición objetivo
    private IEnumerator WaitForRobotToReachPosition(float[] targetPositions, float tolerance)
    {
        bool positionReached = false;
        float timeout = 30f; // Tiempo máximo de espera en segundos
        float elapsedTime = 0f;
        float lastLogTime = -999f;
        float maxDifference = 999f;

        while (!positionReached && elapsedTime < timeout)
        {
            // Obtener las posiciones actuales del robot
            float[] currentPositions = jointPositionSubscriber.GetLastKnownPositions();

            if (currentPositions == null || currentPositions.Length != targetPositions.Length)
            {
                if (elapsedTime - lastLogTime >= 2.0f)
                {
                    Debug.LogWarning("[SEND RECORD] Esperando lecturas de telemetría articular...");
                    lastLogTime = elapsedTime;
                }
                yield return new WaitForSeconds(0.1f);
                elapsedTime += 0.1f;
                continue;
            }

            positionReached = true;
            maxDifference = 0f;
            for (int i = 0; i < targetPositions.Length; i++)
            {
                float difference = Mathf.Abs(currentPositions[i] - targetPositions[i]);
                if (difference > maxDifference)
                    maxDifference = difference;

                if (difference > tolerance)
                {
                    positionReached = false;
                }
            }

            if (!positionReached)
            {
                if (elapsedTime - lastLogTime >= 2.0f)
                {
                    Debug.Log($"[SEND RECORD] ⏳ Esperando setpoint grabado (t={elapsedTime:F1}s / {timeout:F0}s) - Error articular máx: {maxDifference:F2}° (tolerancia: ±{tolerance:F1}°)");
                    lastLogTime = elapsedTime;
                }

                yield return new WaitForSeconds(0.1f);
                elapsedTime += 0.1f;
            }
            else
            {
                Debug.Log($"[SEND RECORD] ✅ Setpoint alcanzado en {elapsedTime:F1}s (error máx: {maxDifference:F3}° <= ±{tolerance:F1}°).");
            }
        }

        if (elapsedTime >= timeout)
        {
            Debug.LogWarning($"[SEND RECORD] ⚠️ Tiempo de espera excedido ({timeout:F0}s). Error remanente: {maxDifference:F2}°. Continuando con siguiente comando...");
        }
    }

    // Método auxiliar para calcular las diferencias absolutas entre posiciones
    private float[] GetDifferences(float[] current, float[] target)
    {
        float[] differences = new float[current.Length];
        for (int i = 0; i < current.Length; i++)
        {
            differences[i] = Mathf.Abs(current[i] - target[i]);
        }
        return differences;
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

    // Método para guardar las posiciones cartesianas en un archivo txt
    private void GuardarEnTxt()
    {
        string filePath = Path.Combine(savePath, "RecordPoints.txt"); // Definir la ruta completa del archivo

        try
        {
            using (StreamWriter writer = new StreamWriter(filePath))
            {
                // Escribir la primera línea con la palabra "cartesiano"
                writer.WriteLine("cartesiano");
                
                for (int i = 0; i < cartesianPositionsList.Count; i++)
                {
                    // Incluir la velocidad, delay y los 4 valores de la pinza como parámetros adicionales
                    float[] pinza = (endoWristPositionsList.Count > i) ? endoWristPositionsList[i] : new float[4];
                    string line = string.Format(
                        System.Globalization.CultureInfo.InvariantCulture,
                        "{0},{1},{2},{3},{4},{5},{6},{7},{8:F6},{9:F6},{10:F6},{11:F6}",
                        cartesianPositionsList[i][0], cartesianPositionsList[i][1],
                        cartesianPositionsList[i][2], cartesianPositionsList[i][3],
                        cartesianPositionsList[i][4], cartesianPositionsList[i][5],
                        speedList[i], delayList[i],
                        pinza[0], pinza[1], pinza[2], pinza[3]);
                    writer.WriteLine(line); // Escribir cada línea en el archivo
                }
            }

            Debug.Log($"Archivo guardado en: {filePath}");
            // No se limpian las listas aquí para permitir agregar más posiciones si es necesario
        }
        catch (IOException ex)
        {
            Debug.LogError($"Error al guardar el archivo: {ex.Message}");
        }
    }
}
