/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/

using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.UI;
using RosSharp.RosBridgeClient;
using System.Collections;

/// <summary>
/// Gestiona la recolección, validación y envío de trayectorias articulares (punto a punto).
/// Permite manipular los ángulos de los motores manualmente mediante sliders y envía
/// secuencias de movimiento fluido al robot físico a través de ROS 2.
/// </summary>
public class ControlArticular : MonoBehaviour
{
    [Header("UI - Controles de Motores (Sliders)")]
    public Slider[] jointSliders;
    public InputField[] jointValueInputs;
    public Button[] increaseButtons;
    public Button[] decreaseButtons;

    [Header("UI - Control de Velocidad")]
    public Slider speedSlider;
    public InputField speedValueInput;
    public Button increaseSpeedButton;
    public Button decreaseSpeedButton;

    [Header("UI - Controles de Trayectoria")]
    [Tooltip("Tiempo de espera en segundos asociado al comando de movimiento.")]
    public InputField delayInputField;
    
    public Button sendButton;
    public Button addButton;
    public Button removeButton;
    public Button saveTxtButton;
    public Text coordinatesDisplay;
    
    [Header("Enlaces ROS 2")]
    public Ros2CommandSender ros2CommandSender;
    public JointPositionSubscriber jointPositionSubscriber;
    public MGD_Subscriber MGD_Subscriber;
    public EndoWristSubscriber endoWristSubscriber;

    [Header("Componentes Robot URDF")]
    [Tooltip("Escritores de estado para actualizar la rotación del robot virtual.")]
    public JointStateWriter[] jointStateWriters;

    [Header("Seguridad")]
    [Tooltip("Asigna aquí tu caja de texto para mostrar los avisos de seguridad (no contamina la lista de puntos).")]
    public Text safetyWarningText;

    [Header("Posición Inicial por Defecto (Home)")]
    [Tooltip("Configuración centralizada Home. Si no está asignada, buscará RobotHomeConfig.Instance.")]
    public RobotHomeConfig homeConfig;

    [Tooltip("Ángulos articulares por defecto en grados (J1 a J6) para el estado inicial Home.")]
    public float[] defaultHomeJoints = (float[])RobotHomeConfig.DefaultJoints.Clone();

    // --- Estado Interno de Trayectoria ---

    private float[] jointPositions = (float[])RobotHomeConfig.DefaultJoints.Clone();
    private float speed = 10f;
    private float delay = 0f;
    private bool isArticularModeActive = false;
    
    /// <summary>Lista de puntos articulares (en grados) ingresados por el usuario.</summary>
    private List<float[]> jointPositionsList = new List<float[]>();
    
    /// <summary>Posiciones de la herramienta EndoWrist asociadas a cada punto.</summary>
    private List<float[]> endoWristPositionsList = new List<float[]>();
    
    private List<float> speedList = new List<float>();
    private List<float> delayList = new List<float>();
    
    /// <summary>Resultados de cinemática directa (XYZ, RxRyRz) asociados a cada punto agregado.</summary>
    private Dictionary<int, string> pointToDirectaResult = new Dictionary<int, string>();
    
    // --- Sincronización ROS a Unity (Hilos) ---

    private Queue<int> pendingMGDIndices = new Queue<int>();
    private bool hasPendingMGD = false;
    private string pendingMGDMessage = null;
    private float[] pendingInitialJoints = null;
    private bool hasPendingInitialJoints = false;

    private string savePath = "/home/miguel/Interfaz Unity AN5"; // TODO: Reemplazar con Application.dataPath



    void Start()
    {
        // Asignar listeners a los botones principales
        if (sendButton != null)
        {
            sendButton.onClick.AddListener(() =>
            {
                StartCoroutine(SendSplineCommandsWithDelay());
            });
        }

        if (addButton != null)
        {
            addButton.onClick.AddListener(AddJointPosition);
        }

        if (removeButton != null)
        {
            removeButton.onClick.AddListener(RemoveLastJointPosition);
        }

        if (saveTxtButton != null)
        {
            saveTxtButton.onClick.AddListener(GuardarEnTxt);
        }

        // Obtener la posición articular Home configurada
        float[] initialHome = (homeConfig != null) ? homeConfig.GetHomeJoints() :
                              (RobotHomeConfig.Instance != null ? RobotHomeConfig.Instance.GetHomeJoints() : defaultHomeJoints);

        for (int i = 0; i < jointPositions.Length && i < initialHome.Length; i++)
        {
            jointPositions[i] = initialHome[i];
        }

        SetSliderLimits(); // Establecer límites para los sliders de articulaciones

        // Configurar eventos para sliders y campos de entrada de articulaciones
        for (int i = 0; i < jointSliders.Length; i++)
        {
            int index = i;
            jointSliders[i].onValueChanged.AddListener(value => OnSliderValueChanged(index, value));
            jointValueInputs[i].onEndEdit.AddListener(value => OnInputFieldValueChanged(index, value));
        }

        // Configurar eventos para botones de aumentar y disminuir articulaciones
        for (int i = 0; i < increaseButtons.Length; i++)
        {
            int index = i;
            increaseButtons[i].onClick.AddListener(() => IncreaseJointValue(index));
            decreaseButtons[i].onClick.AddListener(() => DecreaseJointValue(index));
        }

        // Configurar eventos para botones de velocidad
        if (increaseSpeedButton != null)
        {
            increaseSpeedButton.onClick.AddListener(IncreaseSpeedValue);
        }

        if (decreaseSpeedButton != null)
        {
            decreaseSpeedButton.onClick.AddListener(DecreaseSpeedValue);
        }

        // Configurar slider y campo de entrada de velocidad
        if (speedSlider != null)
        {
            speedSlider.minValue = 1f;
            speedSlider.maxValue = 100f;
            speedSlider.wholeNumbers = true;
            speedSlider.value = speed;
            speedSlider.onValueChanged.AddListener(OnSpeedSliderValueChanged);
        }

        if (speedValueInput != null)
        {
            speedValueInput.text = speed.ToString();
            speedValueInput.onEndEdit.AddListener(OnSpeedInputFieldValueChanged);
        }

        // Configurar campo de entrada de delay
        if (delayInputField != null)
        {
            delayInputField.text = delay.ToString();
            delayInputField.onEndEdit.AddListener(OnDelayInputFieldValueChanged);
            delayInputField.interactable = false; // Deshabilitar por defecto
        }

        // Suscribirse a eventos de actualización de posiciones articulares
        if (jointPositionSubscriber != null)
        {
            jointPositionSubscriber.OnJointPositionsUpdated += UpdateInitialJointPositions;
            jointPositionSubscriber.StartUpdating();
        }

        // Suscribirse a eventos de resultados de cinemática directa
        if (MGD_Subscriber != null)
        {
            MGD_Subscriber.OnInverseKinematicsResultReceived += ReceiveDirectaKinematicsResult;
            Debug.Log("ControlArticular suscrito a OnInverseKinematicsResultReceived.");
        }
        else
        {
            Debug.LogError("MGD_Subscriber no está asignado en el inspector.");
        }

        // Determinar postura inicial: usar telemetría real si ya se recibió, de lo contrario la postura Home
        float[] startPositions = (jointPositionSubscriber != null && jointPositionSubscriber.HasReceivedTelemetry())
            ? jointPositionSubscriber.GetLastKnownPositions()
            : jointPositions;

        // Actualizar UI inicial con valores Home (o reales si ya llegaron)
        ApplyInitialJointPositionsToUI(startPositions);

        // Posicionar el robot virtual URDF en la postura Home
        if (jointStateWriters != null)
        {
            for (int i = 0; i < jointStateWriters.Length && i < startPositions.Length; i++)
            {
                if (jointStateWriters[i] != null)
                {
                    jointStateWriters[i].InterpolationEnabled = false;
                    jointStateWriters[i].UnlockWriting();
                    jointStateWriters[i].Write(startPositions[i] * Mathf.Deg2Rad);
                }
            }
        }
    }

    // Establecer límites para los sliders de articulaciones
    private void SetSliderLimits()
    {
        jointSliders[0].minValue = -90f;
        jointSliders[0].maxValue = 90f;
        jointSliders[1].minValue = -145f;
        jointSliders[1].maxValue = -45f;
        jointSliders[2].minValue = -152f;
        jointSliders[2].maxValue = 152f;
        jointSliders[3].minValue = -233f;
        jointSliders[3].maxValue = 89f;
        jointSliders[4].minValue = -160f;
        jointSliders[4].maxValue = 160f;
        jointSliders[5].minValue = -179f;
        jointSliders[5].maxValue = 90f;
    }

    // Manejar el cambio de valor en los sliders de articulaciones
    private void OnSliderValueChanged(int index, float value)
    {
        if (!isArticularModeActive)
        {
            isArticularModeActive = true;
            jointPositionSubscriber.StopUpdating(); // Detener actualizaciones automáticas
        }

        float roundedValue = Mathf.Round(value * 100f) / 100f; // Redondear a dos decimales
        jointPositions[index] = roundedValue;
        jointSliders[index].value = roundedValue; // Actualizar slider con valor redondeado
        jointStateWriters[index].Write(roundedValue * Mathf.Deg2Rad); // Actualizar URDF

        if (jointValueInputs != null && jointValueInputs.Length > index)
        {
            jointValueInputs[index].text = $"{roundedValue}";
        }

        Debug.Log($"Articulación {index + 1} ajustada a {jointPositions[index]}°.");
    }

    // Manejar el cambio de valor en los campos de entrada de articulaciones
    private void OnInputFieldValueChanged(int index, string value)
    {
        if (float.TryParse(value, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float result))
        {
            if (!isArticularModeActive)
            {
                isArticularModeActive = true;
                jointPositionSubscriber.StopUpdating();
            }
            result = Mathf.Clamp(result, jointSliders[index].minValue, jointSliders[index].maxValue);
            jointPositions[index] = result;
            jointSliders[index].value = result; // Actualizar slider con valor ingresado
            jointStateWriters[index].Write(result * Mathf.Deg2Rad); // Actualizar URDF
            Debug.Log($"Articulación {index + 1} ajustada a {result}° desde el campo de entrada.");
        }
    }

    // Aumentar el valor de una articulación específica
    private void IncreaseJointValue(int index)
    {
        if (!isArticularModeActive)
        {
            isArticularModeActive = true;
            jointPositionSubscriber.StopUpdating();
        }
        float newValue = jointPositions[index] + 1f;
        newValue = Mathf.Clamp(newValue, jointSliders[index].minValue, jointSliders[index].maxValue);
        jointPositions[index] = newValue;
        jointSliders[index].value = newValue;
        jointStateWriters[index].Write(newValue * Mathf.Deg2Rad);

        if (jointValueInputs != null && jointValueInputs.Length > index)
        {
            jointValueInputs[index].text = $"{newValue}";
        }

        Debug.Log($"Articulación {index + 1} incrementada a {newValue}°.");
    }

    // Disminuir el valor de una articulación específica
    private void DecreaseJointValue(int index)
    {
        if (!isArticularModeActive)
        {
            isArticularModeActive = true;
            jointPositionSubscriber.StopUpdating();
        }
        float newValue = jointPositions[index] - 1f;
        newValue = Mathf.Clamp(newValue, jointSliders[index].minValue, jointSliders[index].maxValue);
        jointPositions[index] = newValue;
        jointSliders[index].value = newValue;
        jointStateWriters[index].Write(newValue * Mathf.Deg2Rad);

        if (jointValueInputs != null && jointValueInputs.Length > index)
        {
            jointValueInputs[index].text = $"{newValue}";
        }

        Debug.Log($"Articulación {index + 1} decrementada a {newValue}°.");
    }

    // Manejar el cambio de valor en el slider de velocidad
    private void OnSpeedSliderValueChanged(float value)
    {
        speed = Mathf.Round(value); // Redondear al entero más cercano
        speedSlider.value = speed; // Actualizar slider con valor redondeado
        if (speedValueInput != null)
        {
            speedValueInput.text = speed.ToString();
            Debug.Log($"Velocidad ajustada a: {speed}");
        }
    }

    // Manejar el cambio de valor en el campo de entrada de velocidad
    private void OnSpeedInputFieldValueChanged(string value)
    {
        if (float.TryParse(value, out float result))
        {
            result = Mathf.Round(result); // Redondear al entero más cercano
            result = Mathf.Clamp(result, speedSlider.minValue, speedSlider.maxValue);
            speed = result;
            speedSlider.value = result; // Actualizar slider con nuevo valor
            Debug.Log($"Velocidad configurada a {speed}.");
        }
        else
        {
            speedValueInput.text = speed.ToString(); // Revertir a último valor válido
        }
    }

    // Aumentar la velocidad en 1 unidad
    private void IncreaseSpeedValue()
    {
        float newSpeed = speed + 1f;
        newSpeed = Mathf.Clamp(newSpeed, speedSlider.minValue, speedSlider.maxValue);
        speed = newSpeed;
        speedSlider.value = newSpeed;
        speedValueInput.text = newSpeed.ToString();
        Debug.Log($"Velocidad incrementada a {newSpeed}.");
    }

    // Disminuir la velocidad en 1 unidad
    private void DecreaseSpeedValue()
    {
        float newSpeed = speed - 1f;
        newSpeed = Mathf.Clamp(newSpeed, speedSlider.minValue, speedSlider.maxValue);
        speed = newSpeed;
        speedSlider.value = newSpeed;
        speedValueInput.text = newSpeed.ToString();
        Debug.Log($"Velocidad decrementada a {newSpeed}.");
    }

    // Manejar el cambio de valor en el campo de entrada de delay
    private void OnDelayInputFieldValueChanged(string value)
    {
        if (float.TryParse(value, out float result))
        {
            delay = Mathf.Max(0, result); // Asegurar que el delay no sea negativo
            Debug.Log($"Tiempo de espera configurado a {delay} segundos.");
        }
        else
        {
            delayInputField.text = delay.ToString(); // Revertir a último valor válido
        }
    }

    // Recibir las posiciones de las articulaciones desde el suscriptor (hilo secundario de ROS)
    private void UpdateInitialJointPositions(float[] initialPositions)
    {
        if (isArticularModeActive || initialPositions == null)
            return;

        pendingInitialJoints = (float[])initialPositions.Clone();
        hasPendingInitialJoints = true;
    }

    // Aplicar las posiciones articulares a los Sliders e InputFields de forma segura en el hilo principal de Unity
    private void ApplyInitialJointPositionsToUI(float[] initialPositions)
    {
        if (isArticularModeActive || initialPositions == null)
            return;

        for (int i = 0; i < initialPositions.Length && i < jointSliders.Length; i++)
        {
            float roundedValue = Mathf.Round(initialPositions[i] * 100f) / 100f; // Redondear a dos decimales

            // Usar SetValueWithoutNotify para no disparar OnSliderValueChanged (que bloquearía jointPositionSubscriber al inicio)
            if (jointSliders[i] != null)
                jointSliders[i].SetValueWithoutNotify(roundedValue);

            jointPositions[i] = roundedValue;      // Guardar en el array de posiciones

            if (jointStateWriters != null && jointStateWriters.Length > i && jointStateWriters[i] != null)
                jointStateWriters[i].Write(roundedValue * Mathf.Deg2Rad);  // Actualizar URDF

            if (jointValueInputs != null && jointValueInputs.Length > i && jointValueInputs[i] != null)
            {
                jointValueInputs[i].text = roundedValue.ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
            }
        }
    }

    /// <summary>
    /// Refresca los Sliders e InputFields con los valores articulares actuales.
    /// Garantiza que al abrir la pestaña Articular, las casillas muestren siempre su valor Home.
    /// </summary>
    public void RefreshUI()
    {
        for (int i = 0; i < jointPositions.Length && i < jointSliders.Length; i++)
        {
            if (jointSliders[i] != null)
                jointSliders[i].SetValueWithoutNotify(jointPositions[i]);

            if (jointValueInputs != null && jointValueInputs.Length > i && jointValueInputs[i] != null)
            {
                jointValueInputs[i].text = jointPositions[i].ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
            }
        }
    }

    [ContextMenu("Restablecer Posición Home a Valores de Fábrica")]
    public void ResetHomeToDefaults()
    {
        defaultHomeJoints = (float[])RobotHomeConfig.DefaultJoints.Clone();
        jointPositions = (float[])RobotHomeConfig.DefaultJoints.Clone();
        RefreshUI();
        Debug.Log("[ControlArticular] Valores articulares Home restablecidos a valores de fábrica.");
    }

    // Añadir una posición articular a la lista y enviarla a ROS2
    private void AddJointPosition()
    {
        // Si el usuario escribió directamente en los InputFields, leerlos y actualizar jointPositions
        if (jointValueInputs != null)
        {
            for (int i = 0; i < jointPositions.Length && i < jointValueInputs.Length; i++)
            {
                if (jointValueInputs[i] != null && !string.IsNullOrEmpty(jointValueInputs[i].text))
                {
                    if (float.TryParse(jointValueInputs[i].text.Replace(',', '.'),
                        System.Globalization.NumberStyles.Float,
                        System.Globalization.CultureInfo.InvariantCulture, out float val))
                    {
                        if (jointSliders != null && jointSliders.Length > i && jointSliders[i] != null)
                            val = Mathf.Clamp(val, jointSliders[i].minValue, jointSliders[i].maxValue);
                        jointPositions[i] = val;
                    }
                }
            }
        }
        // Verificación de seguridad centralizada
        float[] prevPositions = jointPositionsList.Count > 0 ? jointPositionsList[jointPositionsList.Count - 1] : null;
        string safetyWarning;
        if (!SafetyRobot.CheckJointJump(jointPositions, prevPositions, out safetyWarning))
        {
            Debug.LogWarning(safetyWarning);
            if (safetyWarningText != null)
                safetyWarningText.text = safetyWarning;
            else if (coordinatesDisplay != null)
                coordinatesDisplay.text = safetyWarning; // fallback
            return;
        }
        // Punto válido: limpiar aviso de seguridad
        if (safetyWarningText != null)
            safetyWarningText.text = string.Empty;

        int newIndex = jointPositionsList.Count; // Índice del punto que se va a agregar

        jointPositionsList.Add((float[])jointPositions.Clone());
        speedList.Add(speed);

        if (endoWristSubscriber != null)
        {
            endoWristPositionsList.Add(endoWristSubscriber.GetLastKnownPositions());
        }
        else 
        {
            endoWristPositionsList.Add(new float[4]); // Valores por defecto si no está asignado
        }

        // Guardar el delay si está activo, de lo contrario 0
        float pointDelay = (DelayModeController.Instance != null && DelayModeController.Instance.IsDelayModeActive()) ? DelayModeController.Instance.GetDelayTime() : 0f;
        delayList.Add(pointDelay);

        // Calcular el MGD directamente en Unity (sin esperar respuesta de ROS)
        // Esto evita la condición de carrera que causaba "Sin MGD" en el archivo TXT.
        string mgdResult = MGD_Node.ComputeMGD(jointPositions);
        pointToDirectaResult[newIndex] = mgdResult;
        Debug.Log($"MGD calculado localmente para punto {newIndex}: {mgdResult}");

        // Enviar igualmente a ROS para mantener la visualización en la interfaz
        string jointPositionsString = string.Join(",", jointPositions);
        ros2CommandSender.SendCommandToTopic("/input_joint_position", jointPositionsString);
        Debug.Log($"Enviado al tópico de cinemática directa (/input_joint_position): {jointPositionsString}");

        // Actualizar la visualización de puntos
        UpdateCoordinatesDisplay();
    }

    // Eliminar la última posición articular de la lista
    private void RemoveLastJointPosition()
    {
        if (jointPositionsList.Count > 0)
        {
            jointPositionsList.RemoveAt(jointPositionsList.Count - 1);
            speedList.RemoveAt(speedList.Count - 1);
            delayList.RemoveAt(delayList.Count - 1);
            if (endoWristPositionsList.Count > 0)
            {
                endoWristPositionsList.RemoveAt(endoWristPositionsList.Count - 1);
            }

            int removedIndex = jointPositionsList.Count;
            if (pointToDirectaResult.ContainsKey(removedIndex))
            {
                pointToDirectaResult.Remove(removedIndex);
            }

            // Remover el índice de la cola si está pendiente
            if (pendingMGDIndices.Contains(removedIndex))
            {
                Queue<int> tempQueue = new Queue<int>();
                while (pendingMGDIndices.Count > 0)
                {
                    int index = pendingMGDIndices.Dequeue();
                    if (index != removedIndex)
                    {
                        tempQueue.Enqueue(index);
                    }
                }
                pendingMGDIndices = tempQueue;
            }

            // Actualizar la visualización de puntos
            UpdateCoordinatesDisplay();

            Debug.Log($"Se eliminó la última posición guardada (Punto {removedIndex}).");
        }
        else
        {
            Debug.LogWarning("No hay posiciones guardadas para eliminar.");
        }
    }

    // Recibir y almacenar el resultado de cinemática directa.
    // ATENCIÓN: Este método es llamado desde el hilo secundario de ROS.
    // NO se puede acceder a la UI ni a Corrutinas desde aquí.
    // Solo guardamos el mensaje y lo procesamos en Update() (hilo principal).
    private void ReceiveDirectaKinematicsResult(string messageData)
    {
        Debug.Log("ControlArticular recibió resultado de MGD (hilo ROS): " + messageData);

        if (string.IsNullOrEmpty(messageData))
        {
            Debug.LogWarning("Mensaje de cinemática directa es nulo o vacío.");
            return;
        }

        // Guardar para procesamiento seguro en el hilo principal
        pendingMGDMessage = messageData;
        hasPendingMGD = true;
    }

    void Update()
    {
        // Si el panel articular se hace visible y los InputFields están vacíos (porque el panel inició inactivo),
        // refrescar inmediatamente los textos con los valores de jointPositions.
        if (!isArticularModeActive && jointValueInputs != null && jointValueInputs.Length > 0 &&
            jointValueInputs[0] != null && jointValueInputs[0].gameObject.activeInHierarchy &&
            string.IsNullOrEmpty(jointValueInputs[0].text))
        {
            RefreshUI();
        }

        // Actualizar sliders e inputs desde el robot real de forma segura en el hilo principal
        if (hasPendingInitialJoints && pendingInitialJoints != null)
        {
            hasPendingInitialJoints = false;
            float[] jointsToApply = pendingInitialJoints;
            pendingInitialJoints = null;
            ApplyInitialJointPositionsToUI(jointsToApply);
        }

        // Procesar el resultado MGD en el hilo principal de Unity.
        // El hilo de ROS solo llena 'pendingMGDMessage'; aquí lo consumimos
        // de forma segura para poder modificar la UI y estructuras de datos.
        if (hasPendingMGD && pendingMGDMessage != null)
        {
            hasPendingMGD = false;
            string messageData = pendingMGDMessage;
            pendingMGDMessage = null;

            if (pendingMGDIndices.Count > 0)
            {
                int index = pendingMGDIndices.Dequeue();
                if (!pointToDirectaResult.ContainsKey(index))
                {
                    pointToDirectaResult.Add(index, messageData);
                    Debug.Log($"Resultado de MGD asignado al punto {index}.");
                }
                else
                {
                    Debug.LogWarning($"El punto {index} ya tiene un resultado de MGD.");
                }

                UpdateCoordinatesDisplay();
            }
            else
            {
                Debug.LogWarning("No hay índices pendientes para asignar el resultado de MGD.");
            }
        }
    }

    // Actualizar la visualización de las coordenadas en la interfaz
    private void UpdateCoordinatesDisplay()
    {
        coordinatesDisplay.text = ""; // Limpiar texto anterior
        for (int i = 0; i < jointPositionsList.Count; i++)
        {
            float[] positions = jointPositionsList[i];
            string positionsString = string.Join(", ", positions);
            coordinatesDisplay.text += $"P {i + 1}: {positionsString}  Speed: {speedList[i]}";
            
            if (endoWristPositionsList.Count > i)
            {
                float[] ewp = endoWristPositionsList[i];
                coordinatesDisplay.text += $", Pinza: [{ewp[0]:F2}, {ewp[1]:F2}, {ewp[2]:F2}, {ewp[3]:F2}]";
            }

            // Mostrar el delay si está activo
            if (DelayModeController.Instance != null && DelayModeController.Instance.IsDelayModeActive())
            {
                coordinatesDisplay.text += $"  Delay: {delayList[i]}s";
            }

            // Mostrar el resultado de MGD si está disponible
            if (pointToDirectaResult.ContainsKey(i))
            {
                string mgdResult = pointToDirectaResult[i];
                coordinatesDisplay.text += $"\n    : {FormatCartesianPositions(mgdResult)}";
            }

            coordinatesDisplay.text += "\n";
        }
    }

    // Formatear las posiciones cartesianas recibidas de MGD para mejor visualización
    private string FormatCartesianPositions(string cartesianData)
    {
        string[] parts = cartesianData.Split(',');
        if (parts.Length == 6)
        {
            return $"X: {parts[0]}  Y: {parts[1]}  Z: {parts[2]}  Rx: {parts[3]}  Ry: {parts[4]}  Rz: {parts[5]}";
        }
        else
        {
            return "Datos de posición cartesiana inválidos";
        }
    }

    // Guardar las posiciones en un archivo de texto
    private void GuardarEnTxt()
    {
        string filePath = Path.Combine(savePath, "ArticularPoints.txt"); // Ruta completa del archivo

        using (StreamWriter writer = new StreamWriter(filePath))
        {
            // Escribir la primera línea con la palabra "articular"
            writer.WriteLine("articular");

            for (int i = 0; i < jointPositionsList.Count; i++)
            {
                float[] pinza = (endoWristPositionsList.Count > i) ? endoWristPositionsList[i] : new float[4];
                string pinzaStr = string.Format(
                    System.Globalization.CultureInfo.InvariantCulture,
                    "{0:F6},{1:F6},{2:F6},{3:F6}",
                    pinza[0], pinza[1], pinza[2], pinza[3]);

                if (pointToDirectaResult.TryGetValue(i, out string mgdResult))
                {
                    string line = $"{mgdResult},{speedList[i]},{delayList[i]},{pinzaStr}";
                    writer.WriteLine(line);
                }
                else
                {
                    // Si no está en el diccionario, calcular MGD directamente
                    string mgdCalc = MGD_Node.ComputeMGD(jointPositionsList[i]);
                    string line = $"{mgdCalc},{speedList[i]},{delayList[i]},{pinzaStr}";
                    writer.WriteLine(line);
                }
            }
        }

        Debug.Log($"Archivo de posiciones guardado en: {filePath}");
        // No se limpian las listas para permitir agregar más posiciones si es necesario
    }

    // Enviar comandos de spline con delay al robot
    private IEnumerator SendSplineCommandsWithDelay()
    {
        if (jointPositionsList.Count == 0)
        {
            Debug.LogWarning("[SEND ARTICULAR] ⚠️ No hay comandos de articulaciones para enviar. Agrega al menos un punto.");
            yield break;
        }

        if (ros2CommandSender == null)
        {
            Debug.LogError("[SEND ARTICULAR] ❌ Ros2CommandSender no está configurado en el Inspector.");
            yield break;
        }

        bool isDelayMode = DelayModeController.Instance != null && DelayModeController.Instance.IsDelayModeActive();
        Debug.Log($"[SEND ARTICULAR] 🏁 Iniciando envío de {jointPositionsList.Count} puntos articulares al robot y servos (Modo: {(isDelayMode ? "Paso a paso con Delay / MoveJ" : "Continuo / SplinePTP")})...");

        // Re-validación de seguridad global antes de enviar al robot
        for (int i = 1; i < jointPositionsList.Count; i++)
        {
            string safetyWarning;
            if (!SafetyRobot.CheckJointJump(jointPositionsList[i], jointPositionsList[i - 1], out safetyWarning))
            {
                string errorMsg = $"⚠ BLOQUEO DE SEGURIDAD en P{i + 1}: {safetyWarning}";
                Debug.LogError($"[SEND ARTICULAR] ❌ {errorMsg}");
                if (safetyWarningText != null)
                    safetyWarningText.text = errorMsg;
                else if (coordinatesDisplay != null)
                    coordinatesDisplay.text = errorMsg; // fallback
                yield break;
            }
        }

        // Iniciar actualizaciones de posiciones articulares
        jointPositionSubscriber.StartUpdating();

        // Enviar comandos de preparación antes de los JNTPoint()
        Debug.Log("[SEND ARTICULAR] ⚙️ Enviando comandos de inicialización al robot físico (DragTeachSwitch(0), StopMotion, ResetAllError, StartJOG)...");
        ros2CommandSender.SendCommand("DragTeachSwitch(0)");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("StopMotion()");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("ResetAllError()");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("StartJOG(0,6,0,100)");
        yield return new WaitForSeconds(0.5f);

        ros2CommandSender.SendCommand("StartJOG(0,6,1,100)");
        yield return new WaitForSeconds(0.5f);

        // Añadir un breve delay antes de iniciar los comandos principales
        yield return new WaitForSeconds(1f);

        int batchSize = 5;
        int numBatches = Mathf.CeilToInt(jointPositionsList.Count / (float)batchSize);

        // Procesar y enviar comandos por lotes
        for (int batch = 0; batch < numBatches; batch++)
        {
            int startIdx = batch * batchSize;
            int endIdx = Mathf.Min(startIdx + batchSize, jointPositionsList.Count);

            Debug.Log($"[SEND ARTICULAR] 📦 Enviando lote {batch + 1}/{numBatches} (puntos {startIdx + 1} al {endIdx})...");

            // Enviar JNTPoint() para definir el lote actual en la memoria del robot
            for (int i = startIdx; i < endIdx; i++)
            {
                int localIndex = (i - startIdx) + 1; // Índice local de 1 a batchSize
                float[] jointPos = jointPositionsList[i];
                string jointCommand = string.Format(
                    System.Globalization.CultureInfo.InvariantCulture,
                    "JNTPoint({0},{1},{2},{3},{4},{5},{6})",
                    localIndex, jointPos[0], jointPos[1], jointPos[2], jointPos[3], jointPos[4], jointPos[5]);
                ros2CommandSender.SendCommand(jointCommand);
                yield return new WaitForSeconds(0.05f); // Breve delay entre definiciones de puntos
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

                    // Esperar a que el robot alcance la posición objetivo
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

                    Debug.Log($"[SEND ARTICULAR] Setpoint JNT{localIndex} alcanzado. Esperando delay configurado de {pointDelay:F1}s.");
                    yield return new WaitForSeconds(pointDelay);
                }
            }
            else
            {
                // Modo sin delay
                ros2CommandSender.SendCommand("SplineStart()");
                yield return new WaitForSeconds(0.05f);

                // Enviar comandos SplinePTP para cada punto en el lote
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

                    yield return new WaitForSeconds(0.05f); // Breve delay entre comandos
                }

                ros2CommandSender.SendCommand("SplineEnd()");
                yield return new WaitForSeconds(0.05f);
            }

            Debug.Log($"[SEND ARTICULAR] ✅ Lote {batch + 1}/{numBatches} ejecutado exitosamente.");
            yield return new WaitForSeconds(0.1f);
        }

        int totalSent = jointPositionsList.Count;

        // Limpiar listas y reiniciar estados después de enviar comandos
        jointPositionsList.Clear();
        endoWristPositionsList.Clear();
        delayList.Clear();
        speedList.Clear();
        pointToDirectaResult.Clear();
        pendingMGDIndices.Clear();
        UpdateCoordinatesDisplay();

        // Reactivar actualizaciones automáticas de posiciones articulares y de la pinza
        isArticularModeActive = false;
        jointPositionSubscriber.StartUpdating();
        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();

        Debug.Log($"[SEND ARTICULAR] 🎉 Trayectoria articular ejecutada completamente ({totalSent} puntos enviados). Sistema listo.");
    }

    // Esperar a que el robot alcance la posición objetivo dentro de una tolerancia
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
                    Debug.LogWarning("[SEND ARTICULAR] Esperando lecturas de telemetría articular...");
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
                // Diagnóstico periódico cada 2 segundos para evitar spam en consola
                if (elapsedTime - lastLogTime >= 2.0f)
                {
                    Debug.Log($"[SEND ARTICULAR] ⏳ Esperando setpoint (t={elapsedTime:F1}s / {timeout:F0}s) - Error articular máx: {maxDifference:F2}° (tolerancia: ±{tolerance:F1}°)");
                    lastLogTime = elapsedTime;
                }

                yield return new WaitForSeconds(0.1f);
                elapsedTime += 0.1f;
            }
            else
            {
                Debug.Log($"[SEND ARTICULAR] ✅ Setpoint articular alcanzado en {elapsedTime:F1}s (error máx: {maxDifference:F3}° <= ±{tolerance:F1}°).");
            }
        }

        if (elapsedTime >= timeout)
        {
            Debug.LogWarning($"[SEND ARTICULAR] ⚠️ Tiempo de espera excedido ({timeout:F0}s). Error remanente máximo: {maxDifference:F2}°. Continuando con siguiente instrucción...");
        }
    }

    // Calcular las diferencias absolutas entre posiciones actuales y objetivo
    private float[] GetDifferences(float[] current, float[] target)
    {
        float[] differences = new float[current.Length];
        for (int i = 0; i < current.Length; i++)
        {
            differences[i] = Mathf.Abs(current[i] - target[i]);
        }
        return differences;
    }
}
