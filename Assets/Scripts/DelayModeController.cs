/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/

using System.Globalization;
using UnityEngine;
using UnityEngine.UI;

/// <summary>
/// Controla la activación del modo Delay en la interfaz. 
/// Actúa como un Singleton para proveer el tiempo de retraso a otros scripts.
/// </summary>
public class DelayModeController : MonoBehaviour
{
    [Header("UI - Toggles de Activación")]
    public Toggle delayModeToggle;
    public Toggle secondaryDelayToggle;
    public Toggle tertiaryDelayToggle;

    [Header("UI - Campos de Entrada (Segundos)")]
    public InputField delayInputField;
    public InputField secondaryInputField;
    public InputField tertiaryInputField;

    // --- Estado Interno ---
    private bool isDelayModeActive = false;
    private float delayTime = 0f;
    private bool isSyncingUI = false;

    /// <summary>Singleton para acceder fácilmente desde otros scripts.</summary>
    public static DelayModeController Instance { get; private set; }

    void Awake()
    {
        if (Instance == null)
        {
            Instance = this;
        }
        else if (Instance != this)
        {
            Destroy(gameObject);
        }
    }

    void Start()
    {
        ConfigurarToggle(delayModeToggle);
        ConfigurarToggle(secondaryDelayToggle);
        ConfigurarToggle(tertiaryDelayToggle);

        ConfigurarInputField(delayInputField);
        ConfigurarInputField(secondaryInputField);
        ConfigurarInputField(tertiaryInputField);
    }

    private void ConfigurarToggle(Toggle toggle)
    {
        if (toggle != null)
        {
            toggle.SetIsOnWithoutNotify(false);
            toggle.onValueChanged.AddListener(OnCambioToggleDelay);
        }
    }

    private void ConfigurarInputField(InputField inputField)
    {
        if (inputField != null)
        {
            inputField.onValueChanged.AddListener(OnCambioInputFieldVivo);
            inputField.onEndEdit.AddListener(OnCambioInputFieldDelay);
            inputField.SetTextWithoutNotify(delayTime.ToString("0.##", CultureInfo.InvariantCulture));
            inputField.interactable = false;
        }
    }

    private void OnCambioToggleDelay(bool isOn)
    {
        if (isSyncingUI) return;
        isSyncingUI = true;

        isDelayModeActive = isOn;

        if (delayModeToggle != null) delayModeToggle.SetIsOnWithoutNotify(isDelayModeActive);
        if (secondaryDelayToggle != null) secondaryDelayToggle.SetIsOnWithoutNotify(isDelayModeActive);
        if (tertiaryDelayToggle != null) tertiaryDelayToggle.SetIsOnWithoutNotify(isDelayModeActive);

        if (delayInputField != null) delayInputField.interactable = isDelayModeActive;
        if (secondaryInputField != null) secondaryInputField.interactable = isDelayModeActive;
        if (tertiaryInputField != null) tertiaryInputField.interactable = isDelayModeActive;

        isSyncingUI = false;
        Debug.Log($"[DELAY] Modo Delay {(isDelayModeActive ? $"ACTIVADO ({delayTime:F1}s)" : "DESACTIVADO")}");
    }

    private void OnCambioInputFieldVivo(string value)
    {
        if (isSyncingUI) return;
        if (TryParseInvariant(value, out float nuevoDelay))
        {
            delayTime = Mathf.Max(0f, nuevoDelay);
        }
    }

    private void OnCambioInputFieldDelay(string value)
    {
        if (isSyncingUI) return;
        isSyncingUI = true;

        if (TryParseInvariant(value, out float nuevoDelay))
        {
            delayTime = Mathf.Max(0f, nuevoDelay);
        }

        string formatted = delayTime.ToString("0.##", CultureInfo.InvariantCulture);
        if (delayInputField != null) delayInputField.SetTextWithoutNotify(formatted);
        if (secondaryInputField != null) secondaryInputField.SetTextWithoutNotify(formatted);
        if (tertiaryInputField != null) tertiaryInputField.SetTextWithoutNotify(formatted);

        isSyncingUI = false;
        Debug.Log($"[DELAY] Tiempo de espera configurado en {delayTime:F2} s");
    }

    private static bool TryParseInvariant(string raw, out float val)
    {
        val = 0f;
        if (string.IsNullOrWhiteSpace(raw)) return false;
        return float.TryParse(
            raw.Trim().Replace(',', '.'),
            NumberStyles.Float,
            CultureInfo.InvariantCulture,
            out val);
    }

    public bool IsDelayModeActive()
    {
        return isDelayModeActive;
    }

    /// <summary>
    /// Obtiene el tiempo de delay activo en segundos. Si se provee un InputField local del panel,
    /// intenta leer primero su texto actual por si el usuario aún no cerró la edición.
    /// </summary>
    public float GetDelayTime(InputField panelInputField = null)
    {
        if (!isDelayModeActive)
            return 0f;

        if (panelInputField != null && panelInputField.gameObject.activeInHierarchy &&
            TryParseInvariant(panelInputField.text, out float localVal))
        {
            delayTime = Mathf.Max(0f, localVal);
            return delayTime;
        }

        InputField[] fields = { delayInputField, secondaryInputField, tertiaryInputField };
        foreach (var f in fields)
        {
            if (f != null && f.gameObject.activeInHierarchy && TryParseInvariant(f.text, out float v))
            {
                delayTime = Mathf.Max(0f, v);
                break;
            }
        }
        return delayTime;
    }
}
