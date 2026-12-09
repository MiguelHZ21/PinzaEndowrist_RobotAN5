/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
Modificado: Miguel Hernandez (miguelhernandez@unicauca.edu.co)
            Cristian Gonzalez (cgonzalezg@unicauca.edu.co)
*******************/
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;
using TMPro;

public class Observador : MonoBehaviour
{
    // Referencias a las 4 cámaras
    public Camera camara1;
    public Camera camara2;
    public Camera camara3;
    public Camera camara4;

    public float VelMov;
    public float VelRot;

    [Header("Recuadro Cámara Secundaria (PiP)")]
    [Tooltip("Activa o desactiva la ventana pequeña con la Cámara 4 (o Cámara 1 cuando la 4 está en pantalla principal).")]
    public bool mostrarRecuadro = true;
    [Tooltip("Posición y tamaño normalizados (0..1) del recuadro secundario en pantalla (x, y desde abajo, ancho, alto).")]
    public Rect recuadroViewport = new Rect(0.015f, 0.56f, 0.135f, 0.19f);
    [Tooltip("Centra automáticamente la Cámara 4 sobre la pinza al iniciar.")]
    public bool centrarCamara4EnPinza = true;
    [Range(2f, 60f)]
    [Tooltip("Zoom (Field of View) de la Cámara 4 para encuadrar la pinza centrada.")]
    public float cam4FieldOfView = 5.0f;

    private Vector3 Movimiento;
    private Vector2 Rotacion;
    private Vector3 PosicionInicial;
    private Quaternion RotacionInicial;

    private Vector3 cam4LocalPosInicial;
    private Quaternion cam4LocalRotInicial;
    private bool cam4InicialGuardada = false;
    private Camera camaraActivaActual;
    private Camera camaraRecuadroActual;

    private Texture2D texBorde;

    void Awake()
    {
        PosicionInicial = transform.position;
        RotacionInicial = transform.rotation;
    }

    void Start()
    {
        // Si camara4 no fue asignada en el Inspector, buscarla bajo endo_wrist
        if (camara4 == null)
        {
            GameObject endo = GameObject.Find("endo_wrist");
            if (endo != null)
            {
                camara4 = endo.GetComponentInChildren<Camera>(true);
            }
        }

        if (camara4 != null)
        {
            if (centrarCamara4EnPinza)
            {
                CentrarCamara4EnPinza();
            }
            cam4LocalPosInicial = camara4.transform.localPosition;
            cam4LocalRotInicial = camara4.transform.localRotation;
            cam4InicialGuardada = true;
            // Desactivar AudioListener duplicado en cámara 4 si existiera
            AudioListener al = camara4.GetComponent<AudioListener>();
            if (al != null) al.enabled = false;
        }

        // Activa solo la cámara 1 al inicio
        MostrarSoloCamara(camara1);
    }

    private static bool EstaEscribiendoEnCaja()
    {
        if (EventSystem.current == null)
            return false;

        GameObject selected = EventSystem.current.currentSelectedGameObject;
        if (selected == null)
            return false;

        InputField uiInput = selected.GetComponent<InputField>();
        if (uiInput != null && uiInput.isFocused)
            return true;

        TMP_InputField tmpInput = selected.GetComponent<TMP_InputField>();
        if (tmpInput != null && tmpInput.isFocused)
            return true;

        return false;
    }

    void Update()
    {
        // Si el usuario está escribiendo en cualquier caja de texto (Articular, Cartesiano, etc.),
        // ignorar teclas de cámara (1,2,3,4, R, WASD, IJKL) para no interrumpir la edición.
        if (EstaEscribiendoEnCaja())
            return;

        // Movimiento (WASD / IJKL)
        Movimiento.x = Input.GetAxis("Horizontal") * VelMov * Time.deltaTime;
        Movimiento.y = Input.GetAxis("Vertical") * VelMov * Time.deltaTime;
        Movimiento.z = Input.GetAxis("Altura") * VelMov * Time.deltaTime;
        Rotacion.x = Input.GetAxis("RotHorizontal") * VelRot * Time.deltaTime;

        MoverVista();

        // Reiniciar vista al pulsar R
        if (Input.GetKeyDown(KeyCode.R))
        {
            ReiniciarVista();
        }

        // Conmutar cámaras con las teclas 1, 2, 3 y 4 (teclado superior o numérico)
        if (Input.GetKeyDown(KeyCode.Alpha1) || Input.GetKeyDown(KeyCode.Keypad1))
        {
            MostrarSoloCamara(camara1);
        }
        else if (Input.GetKeyDown(KeyCode.Alpha2) || Input.GetKeyDown(KeyCode.Keypad2))
        {
            MostrarSoloCamara(camara2);
        }
        else if (Input.GetKeyDown(KeyCode.Alpha3) || Input.GetKeyDown(KeyCode.Keypad3))
        {
            MostrarSoloCamara(camara3);
        }
        else if (Input.GetKeyDown(KeyCode.Alpha4) || Input.GetKeyDown(KeyCode.Keypad4))
        {
            if (camara4 != null)
                MostrarSoloCamara(camara4);
        }
    }

    void MoverVista()
    {
        // Si la cámara 4 (pegada a la pinza) está activa, mover su propio Transform
        // para que responda igual a WASD e IJKL sin mover las otras cámaras.
        if (camara4 != null && camaraActivaActual == camara4)
        {
            camara4.transform.Translate(Movimiento.x, Movimiento.z, Movimiento.y);
            camara4.transform.Rotate(0f, Rotacion.x, 0f);
        }
        else
        {
            transform.Translate(Movimiento.x, Movimiento.z, Movimiento.y);
            transform.Rotate(0, Rotacion.x, 0);
        }
    }

    void CentrarCamara4EnPinza()
    {
        if (camara4 == null) return;
        // Posiciona la cámara 4 justo frente al eje de la pinza (Wrist + mandíbulas) para centrarla en el encuadre.
        camara4.transform.localPosition = new Vector3(-0.367f, 0.0015f, 0.803f);
        camara4.transform.localRotation = Quaternion.LookRotation(Vector3.back, Vector3.right);
        camara4.fieldOfView = cam4FieldOfView;
    }

    void ReiniciarVista()
    {
        if (camara4 != null && camaraActivaActual == camara4 && cam4InicialGuardada)
        {
            camara4.transform.localPosition = cam4LocalPosInicial;
            camara4.transform.localRotation = cam4LocalRotInicial;
        }
        else
        {
            transform.position = PosicionInicial;
            transform.rotation = RotacionInicial;
        }
    }

    // Configura la cámara principal a pantalla completa y el recuadro secundario (PiP):
    //   - Si la cámara principal es 1, 2 o 3 -> el recuadro muestra la Cámara 4 (pinza).
    //   - Si la cámara principal es 4       -> el recuadro muestra la Cámara 1.
    void MostrarSoloCamara(Camera camaraActiva)
    {
        if (camaraActiva == null) return;

        if (camara1 != null) camara1.enabled = false;
        if (camara2 != null) camara2.enabled = false;
        if (camara3 != null) camara3.enabled = false;
        if (camara4 != null) camara4.enabled = false;

        // 1. Cámara principal a pantalla completa
        if (!camaraActiva.gameObject.activeSelf)
            camaraActiva.gameObject.SetActive(true);

        camaraActiva.rect = new Rect(0f, 0f, 1f, 1f);
        camaraActiva.depth = 0f;
        camaraActiva.enabled = true;
        camaraActivaActual = camaraActiva;

        // 2. Cámara del recuadro pequeño (solo Cámara 4 o Cámara 1 según la regla)
        Camera camSecundaria = (camaraActiva == camara4) ? camara1 : camara4;
        if (mostrarRecuadro && camSecundaria != null && camSecundaria != camaraActiva)
        {
            if (!camSecundaria.gameObject.activeSelf)
                camSecundaria.gameObject.SetActive(true);

            camSecundaria.rect = recuadroViewport;
            camSecundaria.depth = 10f;
            camSecundaria.enabled = true;
            camaraRecuadroActual = camSecundaria;
        }
        else
        {
            camaraRecuadroActual = null;
        }
    }

    void OnGUI()
    {
        if (!mostrarRecuadro || camaraRecuadroActual == null)
            return;

        if (camaraRecuadroActual.rect != recuadroViewport)
            camaraRecuadroActual.rect = recuadroViewport;

        if (texBorde == null)
        {
            texBorde = new Texture2D(1, 1);
            texBorde.SetPixel(0, 0, new Color(0.85f, 0.85f, 0.85f, 0.9f));
            texBorde.Apply();
        }

        // Convertir coordenadas normalizadas de Camera.rect (origen abajo-izquierda) a OnGUI (origen arriba-izquierda)
        float x = recuadroViewport.x * Screen.width;
        float w = recuadroViewport.width * Screen.width;
        float h = recuadroViewport.height * Screen.height;
        float y = (1f - (recuadroViewport.y + recuadroViewport.height)) * Screen.height;
        float b = 2f;

        // Solo el marco limpio alrededor del recuadro (sin barra ni texto de título)
        GUI.DrawTexture(new Rect(x, y, w, b), texBorde);                 // arriba
        GUI.DrawTexture(new Rect(x, y + h - b, w, b), texBorde);         // abajo
        GUI.DrawTexture(new Rect(x, y, b, h), texBorde);                 // izquierda
        GUI.DrawTexture(new Rect(x + w - b, y, b, h), texBorde);         // derecha
    }
}
