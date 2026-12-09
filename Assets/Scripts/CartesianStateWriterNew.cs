/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/

using System;
using UnityEngine;
using UnityEngine.UI;
using System.Collections;
using System.Collections.Generic;
using System.IO;

/// <summary>
/// Gestiona la recolección, validación y envío de trayectorias cartesianas (punto a punto).
/// Integra la cinemática inversa para transformar los puntos ingresados a instrucciones articulares 
/// para la simulación URDF, y envía los comandos cartesianos al robot físico a través de ROS 2.
/// </summary>
public class CartesianStateWriterNew : MonoBehaviour
{
    [Header("UI - Coordenadas Cartesianas")]
    public InputField posXInputField;
    public InputField posYInputField;
    public InputField posZInputField;
    public InputField oriXInputField;
    public InputField oriYInputField;
    public InputField oriZInputField;

    [Header("UI - Controles de Trayectoria")]
    public Button sendCommandButton;
    public Button addButton;
    public Button removeButton;
    public Button resetButton;
    public Button saveTxtButton;
    public Text coordinatesDisplay;

    [Header("UI - Control de Velocidad")]
    public Slider speedSlider;
    public InputField speedValueInput;
    public Button increaseSpeedButton;
    public Button decreaseSpeedButton;

    [Header("Enlaces ROS 2")]
    public Ros2CommandSender ros2CommandSender;
    public InverseKinematicsSubscriber ikSubscriber;
    public CartesianPositionSubscriber cartesianPositionSubscriber;
    public JointPositionSubscriber jointPositionSubscriber;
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

    [Tooltip("Posición y orientación cartesiana inicial Home (X, Y, Z en mm, Rx, Ry, Rz en grados).")]
    public float[] defaultHomeCartesian = (float[])RobotHomeConfig.DefaultCartesian.Clone();

    // --- Estado Interno de Trayectoria ---

    /// <summary>Comandos articulares para la simulación URDF (no se envían al robot real).</summary>
    private List<string> jointCommands = new List<string>();
    
    /// <summary>Historial de texto formateado para el display de la interfaz.</summary>
    private List<string> cartesianCoordinates = new List<string>();
    
    /// <summary>Comandos cartesianos crudos almacenados desde los InputFields.</summary>
    private List<string> cartesianCommandsList = new List<string>();
    
    /// <summary>Listado secuencial de posiciones [x, y, z, rx, ry, rz] para cálculo de distancias.</summary>
    private List<float[]> cartesianPositionsList = new List<float[]>();
    
    /// <summary>Comandos formateados como CARTPoint(...) listos para envío a ROS 2.</summary>
    private List<string> cartPointCommands = new List<string>();
    
    /// <summary>Resultados IK almacenados por punto (posición objetivo de motores en grados).</summary>
    private List<float[]> ikCartesianPositionsList = new List<float[]>();
    
    /// <summary>Posiciones de la herramienta EndoWrist asociadas a cada punto.</summary>
    private List<float[]> endoWristPositionsList = new List<float[]>();

    private List<float> speedList = new List<float>();
    private List<float> delayList = new List<float>();

    private int pointIndex = 1;
    private float[] currentPositions = (float[])RobotHomeConfig.DefaultCartesian.Clone();
    /// <summary>Semilla articular base (en grados) antes de iniciar la lista de puntos cartesianos.</summary>
    private float[] baseSeedJoints = (float[])RobotHomeConfig.DefaultJoints.Clone();

    // --- Sincronización ROS a Unity (Hilos) ---

    private bool hasNewIkResult = false;
    private float[] pendingIkResult = null;
    private bool pendingNaNError = false;
    private bool awaitingInverseKinematics = false;
    private bool isListening = true;
    private bool isManualEditing = false;

    private bool isSendingTrajectory = false;

    private string savePath = "/home/miguel/Interfaz Unity AN5"; // TODO: Reemplazar con Application.dataPath

    void Start()
    {
        // Obtener postura cartesiana Home configurada (priorizando RobotHomeConfig)
        float[] initialCartHome = (homeConfig != null) ? homeConfig.GetHomeCartesian() : RobotHomeConfig.GetConfiguredHomeCartesian();
        defaultHomeCartesian = (float[])initialCartHome.Clone();

        for (int i = 0; i < currentPositions.Length && i < initialCartHome.Length; i++)
        {
            currentPositions[i] = initialCartHome[i];
        }

        // Si ya hay telemetría cartesiana real recibida de ROS, adoptarla; si no, aplicar Home
        if (cartesianPositionSubscriber != null && cartesianPositionSubscriber.HasReceivedTelemetry())
        {
            currentPositions = cartesianPositionSubscriber.GetLastKnownCartesianPositions();
        }

        if (jointPositionSubscriber != null && jointPositionSubscriber.HasReceivedTelemetry())
        {
            baseSeedJoints = jointPositionSubscriber.GetLastKnownPositions();
        }
        else
        {
            baseSeedJoints = RobotHomeConfig.GetConfiguredHomeJoints();
        }

        // Aplicar a los InputFields de la UI
        ApplyCartesianPositionsToUI(currentPositions);

        // Configuración de botones
        addButton.onClick.AddListener(AddCurrentPosition);
        sendCommandButton.onClick.AddListener(() => StartCoroutine(SendCommands()));

        EnsureResetButtonExists();

        if (removeButton != null)
        {
            SetButtonLabel(removeButton.gameObject, "Remove");
            removeButton.onClick = new Button.ButtonClickedEvent();
            removeButton.onClick.AddListener(RemoveLastPosition);
        }

        if (resetButton != null)
        {
            SetButtonLabel(resetButton.gameObject, "Reset");
            resetButton.onClick = new Button.ButtonClickedEvent();
            resetButton.onClick.AddListener(ResetTrajectoryAndSyncRobot);
        }

        savePath = ResolveProjectRootPath(savePath);

        // Configuración del Slider de velocidad
        speedSlider.onValueChanged.AddListener(OnSpeedSliderValueChanged);
        speedSlider.minValue = 1f;
        speedSlider.maxValue = 100f;
        speedSlider.wholeNumbers = true;
        speedSlider.value = 10;
        speedValueInput.text = speedSlider.value.ToString();
        speedValueInput.onEndEdit.AddListener(OnSpeedInputFieldValueChanged);

        // Botones para aumentar y disminuir velocidad
        if (increaseSpeedButton != null)
            increaseSpeedButton.onClick.AddListener(IncreaseSpeedValue);
        if (decreaseSpeedButton != null)
            decreaseSpeedButton.onClick.AddListener(DecreaseSpeedValue);

        // Suscriptor de cinemática inversa (IK)
        if (ikSubscriber != null)
        {
            ikSubscriber.cartesianStateWriter = this;
            ikSubscriber.OnInverseKinematicsResultReceived += ReceiveJointPositions;
        }
        else
        {
            Debug.LogWarning("ikSubscriber no está asignado en el Inspector.");
        }

        // Iniciar la corrutina que actualiza los InputFields
        StartCoroutine(UpdateInputFieldsContinuously());

        // Listener para guardar en .txt
        if (saveTxtButton != null)
            saveTxtButton.onClick.AddListener(GuardarEnTxt);
    }

    void Update()
    {
        // Si el panel cartesiano se activa y los campos están vacíos, rellenar con currentPositions (Home)
        if (!isManualEditing && posXInputField != null && posXInputField.gameObject.activeInHierarchy &&
            string.IsNullOrEmpty(posXInputField.text))
        {
            ApplyCartesianPositionsToUI(currentPositions);
        }

        // Detecta si el usuario está editando manualmente los InputFields
        if (!isManualEditing &&
           (posXInputField.isFocused || posYInputField.isFocused || posZInputField.isFocused ||
            oriXInputField.isFocused || oriYInputField.isFocused || oriZInputField.isFocused))
        {
            isListening = false;
            isManualEditing = true;
        }

        // Procesar el resultado IK en el hilo principal de Unity.
        // ROS usa hilos secundarios: llamar StartCoroutine o modificar la UI desde ahí
        // causa un colapso silencioso. Por eso solo guardamos el resultado en el hilo de ROS
        // y lo procesamos aquí, en el hilo principal (Update), donde Unity sí lo permite.
        if (hasNewIkResult && pendingIkResult != null)
        {
            hasNewIkResult = false;
            float[] resultToProcess = pendingIkResult;
            pendingIkResult = null;
            ProcesarJointPositions(resultToProcess);
        }

        // Mostrar error de NaN en el hilo principal (la UI solo puede modificarse aqui)
        if (pendingNaNError)
        {
            pendingNaNError = false;
            coordinatesDisplay.text = "Sin solucion IK para este punto.\nIntenta una posicion diferente.";
            UpdateCoordinatesDisplay();
        }
    }

    // Método para recibir la respuesta de la cinemática inversa (IK)
    // Se mantiene para actualizar el URDF y otros usos.
    public void ReceiveJointPositions(string message)
    {
        if (!awaitingInverseKinematics)
        {
            Debug.LogWarning("Se recibió resultado de IK sin haberlo solicitado.");
            return;
        }

        // Dividir el mensaje
        string[] parts = message.Split(',');

        // Si la respuesta es "Fuera de rango"
        if (parts[0] == "Fuera de rango")
        {
            coordinatesDisplay.text = "Posiciones fuera del rango (IK)";
            awaitingInverseKinematics = false;
            Debug.LogWarning("IK: Posiciones fuera del rango.");
            return;
        }

        // Parsear a float[] con formato invariante (evita problemas con comas/puntos segun el idioma del SO)
        float[] ikResult = new float[6];
        for (int i = 0; i < parts.Length; i++)
        {
            if (!float.TryParse(parts[i], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out ikResult[i]))
            {
                Debug.LogError($"Error al parsear la posición {i}: {parts[i]}");
                awaitingInverseKinematics = false;
                return;
            }
        }

        // Verificar si algún valor es NaN: ocurre cuando Matlab no encuentra solución IK
        // para las coordenadas dadas (singularidad, fuera del espacio de trabajo real, etc.).
        // En ese caso se revierte el punto que se estaba agregando y se avisa al usuario.
        bool hasNaN = false;
        for (int i = 0; i < ikResult.Length; i++)
        {
            if (float.IsNaN(ikResult[i]))
            {
                hasNaN = true;
                break;
            }
        }

        if (hasNaN)
        {
            Debug.LogWarning("IK: Python devolvio NaN. No existe solucion para este punto.");
            awaitingInverseKinematics = false;

            // Revertir los datos ya guardados en las listas para este punto fallido
            if (cartesianPositionsList.Count > 0)   cartesianPositionsList.RemoveAt(cartesianPositionsList.Count - 1);
            if (cartesianCommandsList.Count > 0)    cartesianCommandsList.RemoveAt(cartesianCommandsList.Count - 1);
            if (cartPointCommands.Count > 0)        cartPointCommands.RemoveAt(cartPointCommands.Count - 1);
            if (speedList.Count > 0)                speedList.RemoveAt(speedList.Count - 1);
            if (delayList.Count > 0)                delayList.RemoveAt(delayList.Count - 1);
            if (cartesianCoordinates.Count > 0)     cartesianCoordinates.RemoveAt(cartesianCoordinates.Count - 1);
            if (endoWristPositionsList.Count > 0)   endoWristPositionsList.RemoveAt(endoWristPositionsList.Count - 1);

            // Guardar la notificacion en la cola para mostrarla en el hilo principal
            pendingIkResult = null;
            hasNewIkResult = false;
            pendingNaNError = true;
            return;
        }

        // NO llamamos ProcesarJointPositions() directamente desde aquí.
        // Este método es invocado por el hilo secundario de ROS, y Unity no permite
        // lanzar corrutinas (StartCoroutine) ni modificar la UI desde hilos secundarios.
        // En cambio, guardamos el resultado en una variable y Update() lo procesa de forma segura.
        pendingIkResult = ikResult;
        hasNewIkResult = true;
    }

    // Procesa el resultado de la cinemática inversa (IK)
    private void ProcesarJointPositions(float[] jointPositions)
    {
        // Formatear la cadena con dos decimales para mostrar
        string jointPositionsStr = $"J1: {jointPositions[0]:F2} " +
                                   $"J2: {jointPositions[1]:F2} " +
                                   $"J3: {jointPositions[2]:F2} " +
                                   $"J4: {jointPositions[3]:F2} " +
                                   $"J5: {jointPositions[4]:F2} " +
                                   $"J6: {jointPositions[5]:F2}";

        // Guardar el comando de articulaciones (para uso interno)
        string jointCommand = $"JNTPoint({pointIndex},{string.Join(",", jointPositions)})";
        jointCommands.Add(jointCommand);
        awaitingInverseKinematics = false;
        pointIndex++;

        // Agregar la información de articulaciones a la última línea del display
        if (cartesianCoordinates.Count > 0)
        {
            cartesianCoordinates[cartesianCoordinates.Count - 1] += $"\n{jointPositionsStr}";
        }

        // Actualizar el URDF a través de JointStateWriters (convirtiendo a radianes)
        if (jointStateWriters != null && jointStateWriters.Length == 6)
        {
            for (int i = 0; i < jointStateWriters.Length; i++)
            {
                jointStateWriters[i].Write(jointPositions[i] * Mathf.Deg2Rad);
            }
        }
        else
        {
            Debug.LogError("jointStateWriters no está asignado correctamente (se esperan 6 articulaciones).");
        }

        // *** NUEVO ***
        // Guardar el resultado IK (posición de joints en grados) para usarlo como posición objetivo en modo delay
        ikCartesianPositionsList.Add(jointPositions);

        // Refrescar el display después de un pequeño delay
        StartCoroutine(UpdateCoordinatesDisplayAfterDelay());

        Debug.Log("IK procesada y agregada para URDF: " + jointCommand);
    }
    // Agrega la posición cartesiana tomada de los InputFields.
    // Se envía a la IK para obtener la solución (para URDF) y se crea el comando CARTPoint().
    // AGREGAMOS LOS MÉTODOS STOP/START UPDATING
    public void StopUpdating()
    {
        // En este script no se implementa interpolación; este método es dummy.
        Debug.Log("[CartesianStateWriterNew] StopUpdating() llamado.");
    }

    public void StartUpdating()
    {
        Debug.Log("[CartesianStateWriterNew] StartUpdating() llamado.");
    }
    /// <summary>
    /// Obtiene la postura articular actual del robot (del robot físico si tiene telemetría activa;
    /// de lo contrario, la postura actual donde se encuentre el robot virtual URDF o el Home [0,-120,120,-120,-90,0]).
    /// </summary>
    public float[] GetCurrentRobotJoints()
    {
        if (jointPositionSubscriber != null && jointPositionSubscriber.HasReceivedTelemetry())
        {
            float[] realJoints = jointPositionSubscriber.GetLastKnownPositions();
            if (realJoints != null && realJoints.Length >= 6)
                return (float[])realJoints.Clone();
        }

        if (jointStateWriters != null && jointStateWriters.Length == 6)
        {
            bool allValid = true;
            float[] virtualJoints = new float[6];
            for (int i = 0; i < 6; i++)
            {
                if (jointStateWriters[i] != null && jointStateWriters[i].HasCommandedState)
                    virtualJoints[i] = jointStateWriters[i].GetCommandedDegrees();
                else
                    allValid = false;
            }
            if (allValid)
                return virtualJoints;
        }

        var art = FindObjectOfType<ControlArticular>();
        if (art != null)
        {
            float[] artJoints = art.GetCurrentJointPositions();
            if (artJoints != null && artJoints.Length >= 6)
                return artJoints;
        }

        return RobotHomeConfig.GetConfiguredHomeJoints();
    }

    /// <summary>
    /// Devuelve la semilla articular activa para el siguiente punto cartesiano (Add):
    /// - Si ya hay puntos agregados, usa la solución IK del último punto guardado.
    /// - Si es el primer punto (o tras borrar todo / resetear), usa la postura actual del robot.
    /// </summary>
    public float[] GetActiveIkSeedJoints()
    {
        if (ikCartesianPositionsList.Count > 0)
        {
            float[] lastIk = ikCartesianPositionsList[ikCartesianPositionsList.Count - 1];
            if (lastIk != null && lastIk.Length >= 6)
                return (float[])lastIk.Clone();
        }
        return (float[])baseSeedJoints.Clone();
    }

    private void ApplyJointsToVirtualRobot(float[] jointsDeg, bool interpolate)
    {
        if (jointsDeg == null || jointsDeg.Length < 6 || jointStateWriters == null)
            return;

        for (int i = 0; i < jointStateWriters.Length && i < 6; i++)
        {
            if (jointStateWriters[i] != null)
            {
                jointStateWriters[i].InterpolationEnabled = interpolate;
                jointStateWriters[i].UnlockWriting();
                jointStateWriters[i].Write(jointsDeg[i] * Mathf.Deg2Rad);
            }
        }
    }

    private void AddCurrentPosition()
    {
        // Al presionar Add, se detiene la actualización de los joints para permitir la interpolación.
        if (jointPositionSubscriber != null)
            jointPositionSubscriber.StopUpdating();

        if (jointStateWriters != null && jointStateWriters.Length > 0)
        {
            foreach (var writer in jointStateWriters)
            {
                writer.InterpolationEnabled = true;
                writer.UnlockWriting();
            }
        }

        if (!awaitingInverseKinematics)
        {
            float posX = ParseFloatInvariant(posXInputField.text);
            float posY = ParseFloatInvariant(posYInputField.text);
            float posZ = ParseFloatInvariant(posZInputField.text);
            float oriX = ParseFloatInvariant(oriXInputField.text);
            float oriY = ParseFloatInvariant(oriYInputField.text);
            float oriZ = ParseFloatInvariant(oriZInputField.text);

            float[] x_lim = { -850f, 850f };
            float[] y_lim = { -850f, 850f };
            float[] z_lim = { -250f, 850f };
            float[] rx_lim_1 = { -180f, -20f };
            float[] rx_lim_2 = { 20f, 180f };

            // Verificación de seguridad centralizada (SafetyRobot)
            float[] prevPos = cartesianPositionsList.Count > 0 ? cartesianPositionsList[cartesianPositionsList.Count - 1] : null;
            string safetyWarning;
            if (!SafetyRobot.CheckCartesianJump(posX, posY, posZ, oriX, oriY, oriZ, prevPos, out safetyWarning))
            {
                Debug.LogWarning(safetyWarning);
                if (safetyWarningText != null)
                    safetyWarningText.text = safetyWarning;
                else
                    coordinatesDisplay.text = safetyWarning; // fallback
                return;
            }
            // Punto válido: limpiar aviso de seguridad
            if (safetyWarningText != null)
                safetyWarningText.text = string.Empty;

            if (posX < x_lim[0] || posX > x_lim[1] ||
                posY < y_lim[0] || posY > y_lim[1] ||
                posZ < z_lim[0] || posZ > z_lim[1] ||
                !((oriX >= rx_lim_1[0] && oriX <= rx_lim_1[1]) || (oriX >= rx_lim_2[0] && oriX <= rx_lim_2[1])))
            {
                coordinatesDisplay.text = "Posiciones fuera del rango (Cartesiano)";
                return;
            }

            // Si es el primer punto de la secuencia, capturar la postura actual del robot como semilla base
            if (ikCartesianPositionsList.Count == 0)
            {
                baseSeedJoints = GetCurrentRobotJoints();
            }

            float[] seedJoints = GetActiveIkSeedJoints();

            string cartesianCommand = FormCartesianCommand();
            float[] cartesianPositions = new float[] { posX, posY, posZ, oriX, oriY, oriZ };

            cartesianPositionsList.Add(cartesianPositions);
            cartesianCommandsList.Add(cartesianCommand);

            string cartPointCmd = string.Format(
                System.Globalization.CultureInfo.InvariantCulture,
                "CARTPoint({0},{1},{2},{3},{4},{5},{6})",
                pointIndex, posX, posY, posZ, oriX, oriY, oriZ);
            cartPointCommands.Add(cartPointCmd);

            float currentSpeed = speedSlider.value;
            speedList.Add(currentSpeed);

            float pointDelay = (DelayModeController.Instance != null) ?
                               DelayModeController.Instance.GetDelayTime() : 0f;
            delayList.Add(pointDelay);

            // Obtener posiciones de la pinza
            if (endoWristSubscriber != null)
            {
                endoWristPositionsList.Add(endoWristSubscriber.GetLastKnownPositions());
            }
            else
            {
                endoWristPositionsList.Add(new float[4]); // Si no está asignado, ceros por defecto
            }

            float[] currentPinza = endoWristPositionsList[endoWristPositionsList.Count - 1];
            cartesianCoordinates.Add(FormatForDisplay(cartesianCommand, currentSpeed, pointDelay, currentPinza));
            UpdateCoordinatesDisplay();

            // Enviar pose + semilla articular activa (12 valores) para encadenar la solución IK
            string ikCommandWithSeed = string.Format(
                System.Globalization.CultureInfo.InvariantCulture,
                "{0},{1:F4},{2:F4},{3:F4},{4:F4},{5:F4},{6:F4}",
                cartesianCommand,
                seedJoints[0], seedJoints[1], seedJoints[2],
                seedJoints[3], seedJoints[4], seedJoints[5]);

            ros2CommandSender.SendCommandToTopic(ros2CommandSender.inverseInputTopic, ikCommandWithSeed);
            awaitingInverseKinematics = true;
            Debug.Log($"[CARTESIANO] Punto P{cartesianPositionsList.Count} enviado a IK: {cartesianCommand} | Semilla: [{seedJoints[0]:F2},{seedJoints[1]:F2},{seedJoints[2]:F2},{seedJoints[3]:F2},{seedJoints[4]:F2},{seedJoints[5]:F2}] (Vel={currentSpeed:F0}, Delay={pointDelay:F2}s)");
        }
        else
        {
            Debug.LogWarning("[CARTESIANO] Esperando respuesta de IK del punto anterior...");
        }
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
        clone.name = "Reset_Cart";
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
    /// Borra todos los puntos cartesianos guardados y sincroniza el robot virtual, la semilla IK y los campos
    /// con la posición actual del robot real (si está conectado) o con la postura actual donde esté el robot virtual.
    /// </summary>
    public void ResetTrajectoryAndSyncRobot()
    {
        StopAllCoroutines();

        // Capturar dónde está el robot ahora mismo antes de limpiar las listas
        float[] currentRobotJoints = GetCurrentRobotJoints();

        jointCommands.Clear();
        cartesianCoordinates.Clear();
        cartesianCommandsList.Clear();
        cartesianPositionsList.Clear();
        cartPointCommands.Clear();
        speedList.Clear();
        delayList.Clear();
        ikCartesianPositionsList.Clear();
        endoWristPositionsList.Clear();
        pointIndex = 1;
        awaitingInverseKinematics = false;
        hasNewIkResult = false;
        pendingIkResult = null;
        pendingNaNError = false;
        isManualEditing = false;
        isListening = true;

        if (safetyWarningText != null)
            safetyWarningText.text = string.Empty;

        UpdateCoordinatesDisplay();

        if (jointPositionSubscriber != null)
            jointPositionSubscriber.StartUpdating();
        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();

        bool synced = false;
        if (jointPositionSubscriber != null && jointPositionSubscriber.HasReceivedTelemetry())
        {
            float[] realJoints = jointPositionSubscriber.GetLastKnownPositions();
            if (realJoints != null && realJoints.Length >= 6)
            {
                baseSeedJoints = (float[])realJoints.Clone();
                ApplyJointsToVirtualRobot(realJoints, false);
                synced = true;
            }
        }
        else
        {
            // Sin robot físico conectado: tomar la postura actual donde se encuentra el robot virtual
            baseSeedJoints = (float[])currentRobotJoints.Clone();
            ApplyJointsToVirtualRobot(baseSeedJoints, false);
        }

        if (cartesianPositionSubscriber != null && cartesianPositionSubscriber.HasReceivedTelemetry())
        {
            float[] realCart = cartesianPositionSubscriber.GetLastKnownCartesianPositions();
            if (realCart != null && realCart.Length >= 6)
            {
                ApplyCartesianPositionsToUI(realCart);
                synced = true;
            }
        }
        else
        {
            // Calcular la posición cartesiana correspondiente a donde está el robot (baseSeedJoints)
            float[] virtualCart = MGD_Node.ComputeMGDFloats(baseSeedJoints);
            ApplyCartesianPositionsToUI(virtualCart);
        }

        if (ros2CommandSender != null && ros2CommandSender.IsConnected)
        {
            string resetSeedMsg = string.Format(
                System.Globalization.CultureInfo.InvariantCulture,
                "RESET_SEED,{0:F4},{1:F4},{2:F4},{3:F4},{4:F4},{5:F4}",
                baseSeedJoints[0], baseSeedJoints[1], baseSeedJoints[2],
                baseSeedJoints[3], baseSeedJoints[4], baseSeedJoints[5]);
            ros2CommandSender.SendCommandToTopic(ros2CommandSender.inverseInputTopic, resetSeedMsg);
        }

        StartCoroutine(UpdateInputFieldsContinuously());
        Debug.Log(synced
            ? "[RESET CARTESIANO] ✅ Puntos borrados y semilla/robot virtual sincronizados con la posición del robot real."
            : $"[RESET CARTESIANO] ℹ️ Puntos borrados. Semilla sincronizada con la postura actual del robot virtual: [{baseSeedJoints[0]:F2},{baseSeedJoints[1]:F2},{baseSeedJoints[2]:F2},{baseSeedJoints[3]:F2},{baseSeedJoints[4]:F2},{baseSeedJoints[5]:F2}].");
    }

    public void AbortExecutionOnStop()
    {
        StopAllCoroutines();
        isSendingTrajectory = false;
        awaitingInverseKinematics = false;
        isManualEditing = false;
        isListening = true;
        if (jointPositionSubscriber != null)
            jointPositionSubscriber.StartUpdating();
        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();
        StartCoroutine(UpdateInputFieldsContinuously());
    }

    // Elimina la última posición añadida y revierte la semilla y el robot virtual al punto anterior
    private void RemoveLastPosition()
    {
        awaitingInverseKinematics = false;
        hasNewIkResult = false;
        pendingIkResult = null;

        if (jointCommands.Count > 0)
            jointCommands.RemoveAt(jointCommands.Count - 1);

        if (cartesianCoordinates.Count > 0)
            cartesianCoordinates.RemoveAt(cartesianCoordinates.Count - 1);

        if (cartesianCommandsList.Count > 0)
            cartesianCommandsList.RemoveAt(cartesianCommandsList.Count - 1);

        if (cartesianPositionsList.Count > 0)
            cartesianPositionsList.RemoveAt(cartesianPositionsList.Count - 1);

        if (cartPointCommands.Count > 0)
            cartPointCommands.RemoveAt(cartPointCommands.Count - 1);

        if (speedList.Count > 0)
            speedList.RemoveAt(speedList.Count - 1);

        if (delayList.Count > 0)
            delayList.RemoveAt(delayList.Count - 1);

        // Eliminar también el último resultado IK (posición objetivo)
        if (ikCartesianPositionsList.Count > 0)
            ikCartesianPositionsList.RemoveAt(ikCartesianPositionsList.Count - 1);

        if (endoWristPositionsList.Count > 0)
            endoWristPositionsList.RemoveAt(endoWristPositionsList.Count - 1);

        if (pointIndex > 1)
            pointIndex--;

        // Revertir el robot virtual y los campos cartesianos a la solución del punto anterior (o a la semilla base si quedó vacío)
        float[] targetSeed = GetActiveIkSeedJoints();
        ApplyJointsToVirtualRobot(targetSeed, false);

        if (cartesianPositionsList.Count > 0)
        {
            ApplyCartesianPositionsToUI(cartesianPositionsList[cartesianPositionsList.Count - 1]);
        }
        else
        {
            ApplyCartesianPositionsToUI(MGD_Node.ComputeMGDFloats(targetSeed));
        }

        if (ros2CommandSender != null && ros2CommandSender.IsConnected)
        {
            ros2CommandSender.SendCommandToTopic(ros2CommandSender.inverseInputTopic, "POP_SEED");
        }

        UpdateCoordinatesDisplay();
        Debug.Log($"[REMOVE CARTESIANO] Se eliminó el último punto. Semilla activa revertida a: [{targetSeed[0]:F2},{targetSeed[1]:F2},{targetSeed[2]:F2},{targetSeed[3]:F2},{targetSeed[4]:F2},{targetSeed[5]:F2}].");
    }

    // Corrutina de envío: escribe la trayectoria y la ejecuta Main_node (MoveL.py): MoveL punto a punto
    // con llegada ±2° obligatoria en cada punto (con y sin delay).
    private IEnumerator SendCommands()
    {
        if (isSendingTrajectory)
        {
            Debug.LogWarning("[SEND CARTESIANO] ⚠️ Ya hay una trayectoria en ejecución. Presiona STOP para cancelarla.");
            yield break;
        }
        int totalPoints = cartPointCommands.Count;
        if (totalPoints == 0)
        {
            Debug.LogWarning("[SEND CARTESIANO] ⚠️ No hay comandos CARTPoint para enviar. Agrega al menos un punto.");
            isManualEditing = false;
            isListening = true;
            yield break;
        }

        if (ros2CommandSender == null)
        {
            Debug.LogError("[SEND CARTESIANO] ❌ Ros2CommandSender no está configurado en el Inspector.");
            isManualEditing = false;
            isListening = true;
            yield break;
        }

        // Esperar si hay un cálculo de cinemática inversa en curso para el último punto
        float waitIk = 2.0f;
        while (awaitingInverseKinematics && waitIk > 0f)
        {
            waitIk -= 0.05f;
            yield return new WaitForSeconds(0.05f);
        }

        if (awaitingInverseKinematics)
        {
            Debug.LogError("[SEND CARTESIANO] ❌ Tiempo de espera agotado esperando solución IK del último punto. Abortando envío.");
            isManualEditing = false;
            isListening = true;
            yield break;
        }


        // Re-validación de seguridad global antes de enviar al robot
        for (int i = 1; i < cartesianPositionsList.Count; i++)
        {
            float[] prev = cartesianPositionsList[i - 1];
            float[] curr = cartesianPositionsList[i];
            string safetyWarning;
            if (!SafetyRobot.CheckCartesianJump(curr[0], curr[1], curr[2],
                                                curr[3], curr[4], curr[5],
                                                prev, out safetyWarning))
            {
                string errorMsg = $"⚠ BLOQUEO DE SEGURIDAD en P{i + 1}: {safetyWarning}";
                Debug.LogError($"[SEND CARTESIANO] ❌ {errorMsg}");
                if (safetyWarningText != null)
                    safetyWarningText.text = errorMsg;
                else
                    coordinatesDisplay.text = errorMsg;
                yield break;
            }
        }

        string envioPath = Path.Combine(savePath, "Envio_Cartesiano.txt");
        string writeError;
        if (!EscribirArchivoCartesiano(envioPath, out writeError))
        {
            string msg = $"⚠ No se pudo preparar el envío: {writeError}";
            Debug.LogError($"[SEND CARTESIANO] ❌ {msg}");
            if (safetyWarningText != null) safetyWarningText.text = msg;
            yield break;
        }

        // Al presionar Send, se reactiva la suscripción para actualizar los joints normalmente.
        if (jointPositionSubscriber != null)
            jointPositionSubscriber.StartUpdating();

        // Desactivar la interpolación en los JointStateWriters.
        if (jointStateWriters != null)
        {
            foreach (var writer in jointStateWriters)
            {
                writer.InterpolationEnabled = false;
            }
        }

        if (safetyWarningText != null) safetyWarningText.text = string.Empty;
        Debug.Log($"[SEND CARTESIANO] 🏁 Enviando {totalPoints} puntos a Main_node (MoveL: sin delay continuo / con delay valida ±2° con 5 s de espera)...");

        isSendingTrajectory = true;
        bool ok = false;
        string detalle = "";
        yield return StartCoroutine(ros2CommandSender.RunTrajectoryFile(envioPath, "SEND CARTESIANO",
            (exito, texto) => { ok = exito; detalle = texto; }));
        isSendingTrajectory = false;

        isManualEditing = false;
        isListening = true;
        if (endoWristSubscriber != null)
            endoWristSubscriber.StartUpdating();

        if (!ok)
        {
            // Se conservan los puntos para poder corregir y reenviar.
            string abortMsg = $"⚠ Trayectoria no completada: {detalle}";
            Debug.LogError($"[SEND CARTESIANO] ❌ {abortMsg}");
            if (safetyWarningText != null) safetyWarningText.text = abortMsg;
            else coordinatesDisplay.text = abortMsg;
            yield break;
        }

        if (ikCartesianPositionsList.Count > 0 && ikCartesianPositionsList[ikCartesianPositionsList.Count - 1] != null)
        {
            baseSeedJoints = (float[])ikCartesianPositionsList[ikCartesianPositionsList.Count - 1].Clone();
        }

        // Limpiar listas y restablecer variables.
        jointCommands.Clear();
        cartesianCoordinates.Clear();
        cartesianCommandsList.Clear();
        cartesianPositionsList.Clear();
        cartPointCommands.Clear();
        speedList.Clear();
        delayList.Clear();
        ikCartesianPositionsList.Clear();
        endoWristPositionsList.Clear();
        pointIndex = 1;

        UpdateCoordinatesDisplay();
        Debug.Log($"[SEND CARTESIANO] 🎉 Secuencia cartesiana completada ({totalPoints} puntos; {detalle}). Sistema listo.");
    }

    // Corrutina: Refresca el display después de un pequeño delay
    private IEnumerator UpdateCoordinatesDisplayAfterDelay()
    {
        yield return new WaitForSeconds(0.5f);
        UpdateCoordinatesDisplay();
    }
    // Actualiza el texto del display con las posiciones guardadas (a 2 decimales)
    private void UpdateCoordinatesDisplay()
    {
        if (coordinatesDisplay == null) return;
        coordinatesDisplay.text = "";
        for (int i = 0; i < cartesianCoordinates.Count; i++)
        {
            coordinatesDisplay.text += $"P{i + 1}: {cartesianCoordinates[i]}\n";
        }
    }

    // Formatea los valores de los InputFields en un string "x,y,z,rx,ry,rz"
    // Convierte cualquier string numerico (usando punto o coma) a float usando InvariantCulture
    private float ParseFloatInvariant(string input)
    {
        if (string.IsNullOrEmpty(input)) return 0f;
        input = input.Replace(',', '.');
        if (float.TryParse(input, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float result))
        {
            return result;
        }
        return 0f;
    }

    // Formatea los valores de los InputFields en un string "x,y,z,rx,ry,rz" usando siempre punto decimal
    private string FormCartesianCommand()
    {
        float posX = ParseFloatInvariant(posXInputField.text);
        float posY = ParseFloatInvariant(posYInputField.text);
        float posZ = ParseFloatInvariant(posZInputField.text);
        float oriX = ParseFloatInvariant(oriXInputField.text);
        float oriY = ParseFloatInvariant(oriYInputField.text);
        float oriZ = ParseFloatInvariant(oriZInputField.text);

        return string.Format(
            System.Globalization.CultureInfo.InvariantCulture,
            "{0:F2},{1:F2},{2:F2},{3:F2},{4:F2},{5:F2}",
            posX, posY, posZ, oriX, oriY, oriZ);
    }

    // Formatea para mostrar en pantalla recortado a 2 decimales
    private string FormatForDisplay(string cartesianCommand, float speed, float delaySec, float[] pinza)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        string[] parts = cartesianCommand.Split(',');
        string pinzaStr = pinza != null
            ? string.Format(inv, " | Pinza:[{0:F2},{1:F2},{2:F2},{3:F2}]", pinza[0], pinza[1], pinza[2], pinza[3])
            : "";
        return string.Format(
            inv,
            "X:{0} Y:{1} Z:{2} Rx:{3} Ry:{4} Rz:{5} | Vel:{6:F0} | Delay:{7:F2}s{8}",
            parts[0], parts[1], parts[2], parts[3], parts[4], parts[5], speed, delaySec, pinzaStr);
    }

    // Escribe la trayectoria cartesiana: X,Y,Z,Rx,Ry,Rz,velocidad,delay,pinza x4 (encabezado "cartesiano").
    private bool EscribirArchivoCartesiano(string filePath, out string error)
    {
        error = null;
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        try
        {
            using (StreamWriter writer = new StreamWriter(filePath))
            {
                writer.WriteLine("cartesiano");
                for (int i = 0; i < cartesianPositionsList.Count; i++)
                {
                    float[] pos = cartesianPositionsList[i];
                    float[] pinza = (endoWristPositionsList.Count > i && endoWristPositionsList[i] != null)
                        ? endoWristPositionsList[i] : new float[4];
                    float vel = speedList.Count > i ? speedList[i] : 10f;
                    float del = delayList.Count > i ? delayList[i] : 0f;
                    writer.WriteLine(string.Format(inv,
                        "{0},{1},{2},{3},{4},{5},{6},{7},{8:F6},{9:F6},{10:F6},{11:F6}",
                        pos[0], pos[1], pos[2], pos[3], pos[4], pos[5], vel, del,
                        pinza[0], pinza[1], pinza[2], pinza[3]));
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

    // Guarda en CartesianoPoints.txt las posiciones cartesianas, velocidad, delay y pinza.
    private void GuardarEnTxt()
    {
        string filePath = Path.Combine(savePath, "CartesianoPoints.txt");
        string error;
        if (EscribirArchivoCartesiano(filePath, out error))
            Debug.Log($"Archivo guardado en: {filePath}");
        else
            Debug.LogError($"[CARTESIANO] ❌ No se pudo guardar {filePath}: {error}");
    }

    // Métodos de control de escucha de los InputFields
    public void StopListening()
    {
        isListening = false;
        Debug.Log("Se detuvo la escucha de posiciones cartesianas.");
    }

    public void StartListening()
    {
        isListening = true;
        Debug.Log("Se inició la escucha de posiciones cartesianas.");
    }

    public bool IsListening()
    {
        return isListening;
    }
    // Métodos para el manejo del Slider/InputField de velocidad
    private void OnSpeedSliderValueChanged(float value)
    {
        speedValueInput.text = value.ToString();
    }

    private void OnSpeedInputFieldValueChanged(string value)
    {
        if (float.TryParse(value, out float result))
        {
            result = Mathf.Clamp(result, speedSlider.minValue, speedSlider.maxValue);
            speedSlider.value = result;
        }
    }

    private void IncreaseSpeedValue()
    {
        float newSpeed = speedSlider.value + 1f;
        newSpeed = Mathf.Clamp(newSpeed, speedSlider.minValue, speedSlider.maxValue);
        speedSlider.value = newSpeed;
        speedValueInput.text = newSpeed.ToString();
        Debug.Log($"Velocidad incrementada a: {newSpeed}");
    }

    private void DecreaseSpeedValue()
    {
        float newSpeed = speedSlider.value - 1f;
        newSpeed = Mathf.Clamp(newSpeed, speedSlider.minValue, speedSlider.maxValue);
        speedSlider.value = newSpeed;
        speedValueInput.text = newSpeed.ToString();
        Debug.Log($"Velocidad decrementada a: {newSpeed}");
    }

    /// <summary>
    /// Aplica un array [x,y,z,rx,ry,rz] a los InputFields cartesianos de la UI y actualiza currentPositions.
    /// </summary>
    public void ApplyCartesianPositionsToUI(float[] pos)
    {
        if (pos == null || pos.Length < 6) return;
        if (posXInputField != null) posXInputField.text = pos[0].ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
        if (posYInputField != null) posYInputField.text = pos[1].ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
        if (posZInputField != null) posZInputField.text = pos[2].ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
        if (oriXInputField != null) oriXInputField.text = pos[3].ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
        if (oriYInputField != null) oriYInputField.text = pos[4].ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
        if (oriZInputField != null) oriZInputField.text = pos[5].ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
        currentPositions = (float[])pos.Clone();
    }

    /// <summary>
    /// Refresca los InputFields con las coordenadas cartesianas actuales (útil al abrir el panel).
    /// </summary>
    public void RefreshUI()
    {
        ApplyCartesianPositionsToUI(currentPositions);
    }

    [ContextMenu("Restablecer Posición Home a Valores de Fábrica")]
    public void ResetHomeToDefaults()
    {
        defaultHomeCartesian = (float[])RobotHomeConfig.DefaultCartesian.Clone();
        currentPositions = (float[])RobotHomeConfig.DefaultCartesian.Clone();
        RefreshUI();
        Debug.Log("[CartesianStateWriterNew] Valores cartesianos Home restablecidos a valores de fábrica.");
    }

    // Corrutina: Actualiza continuamente los InputFields con la posición actual del robot
    // (Se sigue utilizando cartesianPositionSubscriber para actualizar la UI solo si hay datos reales)
    private IEnumerator UpdateInputFieldsContinuously()
    {
        while (true)
        {
            if (isListening)
            {
                if (!posXInputField.isFocused && !posYInputField.isFocused && !posZInputField.isFocused &&
                    !oriXInputField.isFocused && !oriYInputField.isFocused && !oriZInputField.isFocused)
                {
                    // Solo actualizar desde telemetría si el suscriptor ya recibió lecturas reales desde ROS
                    if (cartesianPositionSubscriber != null && cartesianPositionSubscriber.HasReceivedTelemetry())
                    {
                        float[] positions = cartesianPositionSubscriber.GetLastKnownCartesianPositions();
                        ApplyCartesianPositionsToUI(positions);
                    }
                }
            }
            yield return new WaitForSeconds(0.5f);
        }
    }
}

