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
    public Button resetButton;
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
    private float[] baseJointPositions = (float[])RobotHomeConfig.DefaultJoints.Clone();
    private float speed = 10f;
    private float delay = 0f;
    private bool isArticularModeActive = false;

    /// <summary>Devuelve una copia de los ángulos articulares actuales del robot virtual en grados.</summary>
    public float[] GetCurrentJointPositions()
    {
        return (float[])jointPositions.Clone();
    }
    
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

        EnsureResetButtonExists();

        if (removeButton != null)
        {
            SetButtonLabel(removeButton.gameObject, "Remove");
            removeButton.onClick = new Button.ButtonClickedEvent();
            removeButton.onClick.AddListener(RemoveLastJointPosition);
        }

        if (resetButton != null)
        {
            SetButtonLabel(resetButton.gameObject, "Reset");
            resetButton.onClick = new Button.ButtonClickedEvent();
            resetButton.onClick.AddListener(ResetTrajectoryAndSyncRobot);
        }

        if (saveTxtButton != null)
        {
            saveTxtButton.onClick.AddListener(GuardarEnTxt);
        }

        savePath = ResolveProjectRootPath(savePath);

        // Obtener la posición articular Home configurada (priorizando RobotHomeConfig)
        float[] initialHome = (homeConfig != null) ? homeConfig.GetHomeJoints() : RobotHomeConfig.GetConfiguredHomeJoints();
        defaultHomeJoints = (float[])initialHome.Clone();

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

        baseJointPositions = (float[])startPositions.Clone();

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

    // Establecer límites para los sliders de articulaciones (acordes al rango del FR5 y al nuevo Home con J1 = -90°)
    private void SetSliderLimits()
    {
        jointSliders[0].minValue = -178f;
        jointSliders[0].maxValue = 178f;
        jointSliders[1].minValue = -175f;
        jointSliders[1].maxValue = 0f;
        jointSliders[2].minValue = -162f;
        jointSliders[2].maxValue = 162f;
        jointSliders[3].minValue = -265f;
        jointSliders[3].maxValue = 89f;
        jointSliders[4].minValue = -175f;
        jointSliders[4].maxValue = 175f;
        jointSliders[5].minValue = -179f;
        jointSliders[5].maxValue = 179f;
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
            jointValueInputs[index].text = $"{roundedValue:F2}";
        }
    }

    // Manejar el cambio de valor en los campos de entrada de articulaciones
    private void OnInputFieldValueChanged(int index, string value)
    {
        if (float.TryParse(value.Replace(',', '.'), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float result))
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
            jointValueInputs[index].text = $"{newValue:F2}";
        }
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
            jointValueInputs[index].text = $"{newValue:F2}";
        }
    }

    // Manejar el cambio de valor en el slider de velocidad
    private void OnSpeedSliderValueChanged(float value)
    {
        speed = Mathf.Round(value); // Redondear al entero más cercano
        speedSlider.value = speed; // Actualizar slider con valor redondeado
        if (speedValueInput != null)
        {
            speedValueInput.text = speed.ToString();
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

        if (jointPositionsList.Count == 0)
        {
            baseJointPositions = (float[])jointPositions.Clone();
        }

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

        // Guardar el delay leyendo del controlador unificado y del campo local si aplica
        float pointDelay = (DelayModeController.Instance != null)
            ? DelayModeController.Instance.GetDelayTime(delayInputField)
            : (delayInputField != null && delayInputField.interactable ? delay : 0f);
        delayList.Add(pointDelay);

        // Calcular el MGD directamente en Unity (sin esperar respuesta de ROS)
        string mgdResult = MGD_Node.ComputeMGD(jointPositions);
        pointToDirectaResult[newIndex] = mgdResult;

        // Enviar igualmente a ROS para mantener la visualización en la interfaz
        string jointPositionsString = string.Join(",", jointPositions);
        if (ros2CommandSender != null)
            ros2CommandSender.SendCommandToTopic("/input_joint_position", jointPositionsString);

        Debug.Log($"[ARTICULAR] Punto P{newIndex + 1} agregado (Speed={speed:F0}, Delay={pointDelay:F2}s).");

        // Actualizar la visualización de puntos
        UpdateCoordinatesDisplay();
    }

    private static string ResolveProjectRootPath(string fallbackPath)
    {
        try
        {
            DirectoryInfo parent = Directory.GetParent(Application.dataPath);
            if (parent != null && parent.Exists)
                return parent.FullName;
        }
        catch { }
        return fallbackPath;
    }

    private static void SetButtonLabel(GameObject btnObj, string textValue)
    {
        if (btnObj == null) return;
        Text uiText = btnObj.GetComponentInChildren<Text>(true);
        if (uiText != null)
            uiText.text = textValue;

        TMPro.TMP_Text tmpText = btnObj.GetComponentInChildren<TMPro.TMP_Text>(true);
        if (tmpText != null)
            tmpText.text = textValue;
    }

    private void EnsureResetButtonExists()
    {
        if (resetButton != null || removeButton == null)
            return;

        GameObject clone = Instantiate(removeButton.gameObject, removeButton.transform.parent);
        clone.name = "Reset";
        RectTransform rmRect = removeButton.GetComponent<RectTransform>();
        RectTransform rstRect = clone.GetComponent<RectTransform>();
        if (rmRect != null && rstRect != null)
        {
            rstRect.anchorMin = rmRect.anchorMin;
            rstRect.anchorMax = rmRect.anchorMax;
            rstRect.pivot = rmRect.pivot;
            rstRect.sizeDelta = rmRect.sizeDelta;
            rstRect.anchoredPosition = rmRect.anchoredPosition + new Vector2(-(rmRect.sizeDelta.x + 10f), 0f);
        }

        SetButtonLabel(clone, "Reset");
        resetButton = clone.GetComponent<Button>();
    }

    /// <summary>
    /// Borra todos los puntos guardados y sincroniza el robot virtual y los sliders
    /// con la posición actual del robot real. Si el robot no está conectado, conserva
    /// la posición virtual actual sin generar error.
    /// </summary>
    public void ResetTrajectoryAndSyncRobot()
    {
        StopAllCoroutines();

        jointPositionsList.Clear();
        endoWristPositionsList.Clear();
        speedList.Clear();
        delayList.Clear();
        pointToDirectaResult.Clear();
        pendingMGDIndices.Clear();

        if (safetyWarningText != null)
            safetyWarningText.text = string.Empty;

        UpdateCoordinatesDisplay();

        isArticularModeActive = false;
        if (jointPositionSubscriber != null)
            jointPositionSubscriber.StartUpdating();
        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();

        if (jointPositionSubscriber != null && jointPositionSubscriber.HasReceivedTelemetry())
        {
            float[] realJoints = jointPositionSubscriber.GetLastKnownPositions();
            if (realJoints != null && realJoints.Length >= 6)
            {
                baseJointPositions = (float[])realJoints.Clone();
                ApplyInitialJointPositionsToUI(realJoints);
                Debug.Log("[RESET ARTICULAR] ✅ Puntos borrados y robot virtual sincronizado con la posición del robot real.");
                return;
            }
        }

        baseJointPositions = (float[])jointPositions.Clone();
        ApplyInitialJointPositionsToUI(baseJointPositions);
        Debug.Log("[RESET ARTICULAR] ℹ️ Puntos borrados. Robot físico sin telemetría activa: se conserva la postura actual.");
    }

    /// <summary>
    /// Detiene inmediatamente cualquier envío en curso cuando se presiona el botón STOP general.
    /// </summary>
    public void AbortExecutionOnStop()
    {
        StopAllCoroutines();
        isSendingTrajectory = false;
        isArticularModeActive = false;
        if (jointPositionSubscriber != null)
            jointPositionSubscriber.StartUpdating();
        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();
    }

    // Eliminar la última posición articular de la lista y volver a la postura del punto anterior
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

            // Restaurar sliders, inputs y robot virtual al punto anterior (o a la postura base si quedó vacía)
            float[] prevJoints = (jointPositionsList.Count > 0)
                ? (float[])jointPositionsList[jointPositionsList.Count - 1].Clone()
                : ((jointPositionSubscriber != null && jointPositionSubscriber.HasReceivedTelemetry())
                    ? jointPositionSubscriber.GetLastKnownPositions()
                    : (float[])baseJointPositions.Clone());

            for (int i = 0; i < prevJoints.Length && i < jointPositions.Length; i++)
            {
                jointPositions[i] = prevJoints[i];
                if (jointStateWriters != null && jointStateWriters.Length > i && jointStateWriters[i] != null)
                {
                    jointStateWriters[i].InterpolationEnabled = false;
                    jointStateWriters[i].UnlockWriting();
                    jointStateWriters[i].Write(prevJoints[i] * Mathf.Deg2Rad);
                }
            }
            RefreshUI();

            // Actualizar la visualización de puntos
            UpdateCoordinatesDisplay();

            Debug.Log($"Se eliminó la última posición guardada (Punto {removedIndex + 1}). Postura revertida al punto anterior.");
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
        }
    }

    // Actualizar la visualización de las coordenadas en la interfaz (recortado a 2 decimales)
    private void UpdateCoordinatesDisplay()
    {
        if (coordinatesDisplay == null) return;
        coordinatesDisplay.text = ""; // Limpiar texto anterior
        var inv = System.Globalization.CultureInfo.InvariantCulture;

        for (int i = 0; i < jointPositionsList.Count; i++)
        {
            float[] p = jointPositionsList[i];
            string jointsStr = string.Format(
                inv,
                "{0:F2}, {1:F2}, {2:F2}, {3:F2}, {4:F2}, {5:F2}",
                p[0], p[1], p[2], p[3], p[4], p[5]);

            float ptDelay = (delayList.Count > i) ? delayList[i] : 0f;
            coordinatesDisplay.text += $"P{i + 1}: [{jointsStr}] | Vel:{speedList[i]:F0} | Delay:{ptDelay:F2}s";

            if (endoWristPositionsList.Count > i && endoWristPositionsList[i] != null)
            {
                float[] ewp = endoWristPositionsList[i];
                coordinatesDisplay.text += string.Format(
                    inv,
                    " | Pinza:[{0:F2},{1:F2},{2:F2},{3:F2}]",
                    ewp[0], ewp[1], ewp[2], ewp[3]);
            }

            if (pointToDirectaResult.ContainsKey(i))
            {
                string mgdResult = pointToDirectaResult[i];
                coordinatesDisplay.text += $"\n   -> {FormatCartesianPositions(mgdResult)}";
            }

            coordinatesDisplay.text += "\n";
        }
    }

    // Formatear las posiciones cartesianas recibidas de MGD a 2 decimales
    private string FormatCartesianPositions(string cartesianData)
    {
        string[] parts = cartesianData.Split(',');
        if (parts.Length == 6)
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            var style = System.Globalization.NumberStyles.Float;
            if (float.TryParse(parts[0], style, inv, out float x) &&
                float.TryParse(parts[1], style, inv, out float y) &&
                float.TryParse(parts[2], style, inv, out float z) &&
                float.TryParse(parts[3], style, inv, out float rx) &&
                float.TryParse(parts[4], style, inv, out float ry) &&
                float.TryParse(parts[5], style, inv, out float rz))
            {
                return string.Format(
                    inv,
                    "X:{0:F2} Y:{1:F2} Z:{2:F2} Rx:{3:F2} Ry:{4:F2} Rz:{5:F2}",
                    x, y, z, rx, ry, rz);
            }
            return $"X:{parts[0]} Y:{parts[1]} Z:{parts[2]} Rx:{parts[3]} Ry:{parts[4]} Rz:{parts[5]}";
        }
        else
        {
            return "Datos de posición cartesiana inválidos";
        }
    }

    // Escribe la trayectoria en formato "articular": J1..J6 en grados (los mismos valores que se
    // agregaron con Add), velocidad, delay y pinza. Main_node ejecuta estas juntas tal cual, sin pasar
    // por la cinemática inversa; el MGD solo se usa para mostrar la pose en pantalla.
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

    // Guardar las posiciones en un archivo de texto (formato articular: juntas en grados)
    private void GuardarEnTxt()
    {
        string filePath = Path.Combine(savePath, "ArticularPoints.txt");
        string error;
        if (EscribirArchivoArticular(filePath, out error))
            Debug.Log($"Archivo articular (juntas en grados) guardado en: {filePath}");
        else
            Debug.LogError($"[ARTICULAR] ❌ No se pudo guardar {filePath}: {error}");
        // No se limpian las listas para permitir agregar más posiciones si es necesario
    }

    private bool isSendingTrajectory = false;

    // Envía los puntos al robot a través de Main_node (misma lógica que los archivos TXT):
    //   - sin delay: spline continuo del controlador, solo se vigilan alarmas;
    //   - con delay: en los puntos con delay se espera la llegada ±2° con tiempo prudente.
    private IEnumerator SendSplineCommandsWithDelay()
    {
        if (isSendingTrajectory)
        {
            Debug.LogWarning("[SEND ARTICULAR] ⚠️ Ya hay una trayectoria en ejecución. Presiona STOP para cancelarla.");
            yield break;
        }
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

        string envioPath = Path.Combine(savePath, "Envio_Articular.txt");
        string writeError;
        if (!EscribirArchivoArticular(envioPath, out writeError))
        {
            string msg = $"⚠ No se pudo preparar el envío: {writeError}";
            Debug.LogError($"[SEND ARTICULAR] ❌ {msg}");
            if (safetyWarningText != null) safetyWarningText.text = msg;
            yield break;
        }

        bool hayDelay = false;
        foreach (float d in delayList) if (d > 0f) { hayDelay = true; break; }
        int total = jointPositionsList.Count;
        Debug.Log($"[SEND ARTICULAR] 🏁 Enviando {total} puntos a Main_node (" +
                  (hayDelay ? "con delay: llegada ±2° en los puntos con delay" : "sin delay: spline continuo") + ")...");
        if (safetyWarningText != null) safetyWarningText.text = string.Empty;

        isSendingTrajectory = true;
        jointPositionSubscriber.StartUpdating();
        bool ok = false;
        string detalle = "";
        yield return StartCoroutine(ros2CommandSender.RunTrajectoryFile(envioPath, "SEND ARTICULAR",
            (exito, texto) => { ok = exito; detalle = texto; }));
        isSendingTrajectory = false;

        isArticularModeActive = false;
        jointPositionSubscriber.StartUpdating();
        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();

        if (!ok)
        {
            // Se conservan los puntos para poder corregir y reenviar.
            string abortMsg = $"⚠ Trayectoria no completada: {detalle}";
            Debug.LogError($"[SEND ARTICULAR] ❌ {abortMsg}");
            if (safetyWarningText != null) safetyWarningText.text = abortMsg;
            yield break;
        }

        if (jointPositionsList.Count > 0 && jointPositionsList[jointPositionsList.Count - 1] != null)
        {
            baseJointPositions = (float[])jointPositionsList[jointPositionsList.Count - 1].Clone();
        }

        // Limpiar listas y reiniciar estados después de completar la trayectoria
        jointPositionsList.Clear();
        endoWristPositionsList.Clear();
        delayList.Clear();
        speedList.Clear();
        pointToDirectaResult.Clear();
        pendingMGDIndices.Clear();
        UpdateCoordinatesDisplay();

        Debug.Log($"[SEND ARTICULAR] 🎉 Trayectoria articular completada ({total} puntos; {detalle}). Sistema listo.");
    }
}
