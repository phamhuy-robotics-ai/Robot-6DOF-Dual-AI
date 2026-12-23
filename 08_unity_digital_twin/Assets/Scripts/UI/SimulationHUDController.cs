using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

namespace HuyRobotics.Sim
{
    /// <summary>
    /// Full procedural Vietnamese UTF-8 uGUI HUD for the 6-DOF Robot Simulation (1280x720+ responsive).
    /// Includes Top Bar (Safety/Presets/Bridge toggle), Left Panel (J1-J6 + SPEED sliders, 4 sorting bins,
    /// TCP readout, hotkeys), Right Panel (OV5647 PiP 320x240 + labels, 13-intent Vietnamese Voice UI,
    /// STM32 UART2 Terminal), and Bottom Subtitle Bar ("Robot trả lời:" + MAX98357A half-duplex lock).
    /// </summary>
    public sealed class SimulationHUDController : MonoBehaviour
    {
        [SerializeField] private PickPlaceStateMachine machine;
        [SerializeField] private WristCameraController wristCamera;
        [SerializeField] private VoiceCommandRouter voiceRouter;
        [SerializeField] private RobotSpeechFeedback speechFeedback;
        [SerializeField] private OrbitCameraController orbitCamera;
        [SerializeField] private AIBridgeClient bridgeClient;
        [SerializeField] private RealPi5SyncClient pi5SyncClient;

        private Canvas hudCanvas;
        private Font uiFont;
        private bool hudBuilt;
        private bool suppressSliderEvents;
        private int resetSeedCounter = 6;

        // Top bar widgets
        private Image statusBadgeBg;
        private Text statusBadgeText;
        private Button bridgeToggleButton;
        private Image bridgeToggleBg;
        private Text bridgeToggleText;
        private Button pi5SyncButton;
        private Image pi5SyncBg;
        private Text pi5SyncText;
        private readonly Button[] presetButtons = new Button[4];
        private readonly Image[] presetButtonBgs = new Image[4];

        // Left panel widgets
        private readonly Slider[] jointSliders = new Slider[6];
        private readonly Text[] jointValueTexts = new Text[6];
        private Slider speedSlider;
        private Text speedValueText;
        private readonly Text[] binCountTexts = new Text[4];
        private Text tcpReadoutText;

        // Right panel widgets
        private RawImage pipRawImage;
        private RectTransform pipOverlayRoot;
        private Text pipHeaderText;
        private Text pipStatusText;
        private readonly List<(RectTransform Root, Image Bg, Text Label)> pipLabels = new List<(RectTransform, Image, Text)>();

        private InputField voiceInputField;
        private Text voiceStatusText;
        private InputField uartInputField;
        private Text uartLogText;
        private ScrollRect uartScrollRect;
        private readonly List<string> terminalLines = new List<string>();

        // Bottom subtitle bar
        private Image subtitleBarBg;
        private Text subtitleText;
        private Text muteBadgeText;
        private Image muteBadgeBg;

        private float nextUiRefreshTime;

        // Palette
        private static readonly Color ColPanelBg = new Color(0.06f, 0.085f, 0.13f, 0.90f);
        private static readonly Color ColCardBg = new Color(0.10f, 0.14f, 0.21f, 0.94f);
        private static readonly Color ColTopBarBg = new Color(0.05f, 0.07f, 0.11f, 0.95f);
        private static readonly Color ColAccentBlue = new Color(0.14f, 0.45f, 0.85f, 1f);
        private static readonly Color ColAccentCyan = new Color(0.18f, 0.78f, 0.92f, 1f);
        private static readonly Color ColBtnDark = new Color(0.18f, 0.24f, 0.34f, 1f);
        private static readonly Color ColBtnRed = new Color(0.84f, 0.17f, 0.17f, 1f);
        private static readonly Color ColBtnAmber = new Color(0.72f, 0.44f, 0.08f, 1f);
        private static readonly Color ColBtnGreen = new Color(0.13f, 0.58f, 0.31f, 1f);
        private static readonly Color ColTextMain = new Color(0.94f, 0.96f, 0.99f, 1f);
        private static readonly Color ColTextMuted = new Color(0.68f, 0.76f, 0.86f, 1f);

        public Canvas HudCanvas => hudCanvas;
        public bool IsHudBuilt => hudBuilt;

        public void Configure(
            PickPlaceStateMachine stateMachine,
            WristCameraController wristCam,
            VoiceCommandRouter voice,
            RobotSpeechFeedback feedback,
            OrbitCameraController orbit,
            AIBridgeClient client)
        {
            machine = stateMachine;
            wristCamera = wristCam;
            voiceRouter = voice;
            speechFeedback = feedback;
            orbitCamera = orbit;
            bridgeClient = client;
        }

        private void Awake()
        {
            ResolveDependencies();
            EnsureHudBuilt();
        }

        private void OnEnable()
        {
            ResolveDependencies();
            EnsureHudBuilt();
            SubscribeEvents();
            RefreshAllDisplays();
        }

        private void OnDisable()
        {
            UnsubscribeEvents();
        }

        private void ResolveDependencies()
        {
            if (machine == null) machine = FindFirstObjectByType<PickPlaceStateMachine>();
            if (wristCamera == null) wristCamera = FindFirstObjectByType<WristCameraController>();
            if (voiceRouter == null) voiceRouter = FindFirstObjectByType<VoiceCommandRouter>();
            if (speechFeedback == null) speechFeedback = FindFirstObjectByType<RobotSpeechFeedback>();
            if (orbitCamera == null) orbitCamera = FindFirstObjectByType<OrbitCameraController>();
            if (bridgeClient == null) bridgeClient = FindFirstObjectByType<AIBridgeClient>();
            if (pi5SyncClient == null) pi5SyncClient = FindFirstObjectByType<RealPi5SyncClient>();
            if (pi5SyncClient == null)
            {
                pi5SyncClient = gameObject.AddComponent<RealPi5SyncClient>();
                pi5SyncClient.Configure(machine);
            }
        }

        private void SubscribeEvents()
        {
            UnsubscribeEvents();
            if (machine != null)
            {
                machine.OnLog += HandleMachineLog;
                machine.OnUartReply += HandleUartReply;
                machine.OnStateChanged += HandleStateChanged;
            }
            if (voiceRouter != null) voiceRouter.OnCommandProcessed += HandleVoiceProcessed;
            if (speechFeedback != null)
            {
                speechFeedback.OnSubtitleChanged += HandleSubtitleChanged;
                speechFeedback.OnSpeakingStateChanged += HandleSpeakingStateChanged;
            }
            if (bridgeClient != null) bridgeClient.OnConnectionStateChanged += HandleBridgeConnectionChanged;
            if (pi5SyncClient != null) pi5SyncClient.OnSyncStatusChanged += HandlePi5SyncChanged;
        }

        private void UnsubscribeEvents()
        {
            if (machine != null)
            {
                machine.OnLog -= HandleMachineLog;
                machine.OnUartReply -= HandleUartReply;
                machine.OnStateChanged -= HandleStateChanged;
            }
            if (voiceRouter != null) voiceRouter.OnCommandProcessed -= HandleVoiceProcessed;
            if (speechFeedback != null)
            {
                speechFeedback.OnSubtitleChanged -= HandleSubtitleChanged;
                speechFeedback.OnSpeakingStateChanged -= HandleSpeakingStateChanged;
            }
            if (bridgeClient != null) bridgeClient.OnConnectionStateChanged -= HandleBridgeConnectionChanged;
            if (pi5SyncClient != null) pi5SyncClient.OnSyncStatusChanged -= HandlePi5SyncChanged;
        }

        public static Font LoadVietnameseFont(int size = 14)
        {
            Font font = Font.CreateDynamicFontFromOSFont(
                new[] { "Segoe UI", "Arial", "Tahoma", "Calibri", "DejaVu Sans" }, size);
            if (font != null) return font;
            font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            return font != null ? font : Resources.GetBuiltinResource<Font>("Arial.ttf");
        }

        public void EnsureHudBuilt()
        {
            if (hudBuilt && hudCanvas != null) return;
            ResolveDependencies();

            uiFont = LoadVietnameseFont(14);
            EnsureEventSystem();

            Transform existing = transform.Find("Simulation HUD Canvas");
            if (existing != null)
            {
                if (Application.isPlaying) Destroy(existing.gameObject);
                else DestroyImmediate(existing.gameObject);
            }

            var canvasGo = new GameObject("Simulation HUD Canvas");
            canvasGo.layer = 5; // UI layer
            canvasGo.transform.SetParent(transform, false);

            hudCanvas = canvasGo.AddComponent<Canvas>();
            hudCanvas.renderMode = RenderMode.ScreenSpaceOverlay;
            hudCanvas.sortingOrder = 10;

            var scaler = canvasGo.AddComponent<CanvasScaler>();
            scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1280f, 720f);
            scaler.screenMatchMode = CanvasScaler.ScreenMatchMode.MatchWidthOrHeight;
            scaler.matchWidthOrHeight = 0.5f;

            canvasGo.AddComponent<GraphicRaycaster>();

            RectTransform root = canvasGo.GetComponent<RectTransform>();
            BuildTopBar(root);
            BuildLeftPanel(root);
            BuildRightPanel(root);
            BuildBottomSubtitleBar(root);

            AppendTerminalLine("[SYS] Sẵn sàng — Bấm ARM (xanh) để cấp quyền chuyển động.");
            AppendTerminalLine("[SYS] OV5647 PiP (320×240, 41.4°) & Voice 13 lệnh đã nạp.");

            hudBuilt = true;
            RefreshAllDisplays();
        }

        private void EnsureEventSystem()
        {
            if (FindFirstObjectByType<EventSystem>() != null) return;
            var es = new GameObject("EventSystem");
            es.transform.SetParent(transform, false);
            es.AddComponent<EventSystem>();
            es.AddComponent<StandaloneInputModule>();
        }

        private void Update()
        {
            if (!hudBuilt) return;
            if (Input.GetKeyDown(KeyCode.F11))
            {
                OnClickToggleFullscreen();
            }
            if (Time.unscaledTime >= nextUiRefreshTime)
            {
                nextUiRefreshTime = Time.unscaledTime + 0.08f;
                RefreshAllDisplays();
            }
        }

        public void RefreshAllDisplays()
        {
            if (!hudBuilt) return;
            RefreshTopBar();
            RefreshJointsAndBins();
            RefreshVisionPip();
            RefreshSubtitleBar();
        }

        // ==================== TOP BAR ====================

        private void BuildTopBar(RectTransform parent)
        {
            RectTransform bar = CreatePanel("TopBar", parent, ColTopBarBg);
            bar.anchorMin = new Vector2(0f, 1f);
            bar.anchorMax = new Vector2(1f, 1f);
            bar.pivot = new Vector2(0.5f, 1f);
            bar.anchoredPosition = Vector2.zero;
            bar.sizeDelta = new Vector2(0f, 48f);

            // Title
            Text title = CreateText("Title", bar, "ROBOT 6-DOF · DUAL AI", 13, FontStyle.Bold, ColTextMain, TextAnchor.MiddleLeft);
            SetRect(title.rectTransform, 10f, 0f, 186f, 48f, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f));

            // Status badge
            RectTransform badge = CreatePanel("StatusBadge", bar, ColBtnAmber);
            SetRect(badge, 200f, 0f, 92f, 30f, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f));
            statusBadgeBg = badge.GetComponent<Image>();
            statusBadgeText = CreateText("Text", badge, "CHỜ ARM", 11, FontStyle.Bold, Color.white, TextAnchor.MiddleCenter);
            Stretch(statusBadgeText.rectTransform, 2f);

            // Safety & tray buttons
            float x = 298f;
            CreateActionButton("BtnEStop", bar, "E-STOP", ColBtnRed, x, 64f, OnClickEStop); x += 68f;
            CreateActionButton("BtnRelease", bar, "Nhả E-STOP", ColBtnAmber, x, 78f, OnClickReleaseEStop); x += 82f;
            CreateActionButton("BtnArm", bar, "ARM", ColBtnGreen, x, 50f, OnClickArm); x += 54f;
            CreateActionButton("BtnReset", bar, "Reset Khay", ColBtnDark, x, 74f, OnClickResetTray); x += 80f;

            // Camera preset buttons
            string[] presetLabels = { "Toàn cảnh", "Trên xuống", "Cận khay", "Cổ tay" };
            float[] presetWidths = { 68f, 72f, 64f, 54f };
            for (int i = 0; i < 4; i++)
            {
                int idx = i;
                Button btn = CreateActionButton("BtnCam" + i, bar, presetLabels[i], ColBtnDark, x, presetWidths[i],
                    () => OnClickCameraPreset((CameraViewPreset)idx));
                presetButtons[i] = btn;
                presetButtonBgs[i] = btn.GetComponent<Image>();
                x += presetWidths[i] + 4f;
            }

            // Live Pi 5 Digital Twin Sync button (mirrors physical robot angles [S1..S6] via http://192.168.2.12:8080/api/state)
            RectTransform pRect = CreatePanel("BtnPi5Sync", bar, ColBtnDark);
            pRect.anchorMin = new Vector2(1f, 0.5f);
            pRect.anchorMax = new Vector2(1f, 0.5f);
            pRect.pivot = new Vector2(1f, 0.5f);
            pRect.anchoredPosition = new Vector2(-244f, 0f);
            pRect.sizeDelta = new Vector2(118f, 30f);
            pi5SyncBg = pRect.GetComponent<Image>();
            pi5SyncButton = pRect.gameObject.AddComponent<Button>();
            pi5SyncButton.targetGraphic = pi5SyncBg;
            pi5SyncButton.onClick.AddListener(OnClickTogglePi5Sync);
            pi5SyncText = CreateText("Text", pRect, "Pi 5 Sync: OFF", 11, FontStyle.Bold, ColTextMain, TextAnchor.MiddleCenter);
            Stretch(pi5SyncText.rectTransform, 3f);

            // Fullscreen toggle button (F11) cleanly left of Bridge AI button (zero overlap at 1280px!)
            RectTransform fRect = CreatePanel("BtnFullscreen", bar, ColBtnDark);
            fRect.anchorMin = new Vector2(1f, 0.5f);
            fRect.anchorMax = new Vector2(1f, 0.5f);
            fRect.pivot = new Vector2(1f, 0.5f);
            fRect.anchoredPosition = new Vector2(-156f, 0f);
            fRect.sizeDelta = new Vector2(82f, 30f);
            Image fBg = fRect.GetComponent<Image>();
            Button fBtn = fRect.gameObject.AddComponent<Button>();
            fBtn.targetGraphic = fBg;
            fBtn.onClick.AddListener(OnClickToggleFullscreen);
            Text fTxt = CreateText("Text", fRect, "Full (F11)", 11, FontStyle.Bold, ColTextMain, TextAnchor.MiddleCenter);
            Stretch(fTxt.rectTransform, 3f);

            // Bridge AI toggle button (right-aligned)
            RectTransform bRect = CreatePanel("BtnBridgeToggle", bar, ColBtnDark);
            bRect.anchorMin = new Vector2(1f, 0.5f);
            bRect.anchorMax = new Vector2(1f, 0.5f);
            bRect.pivot = new Vector2(1f, 0.5f);
            bRect.anchoredPosition = new Vector2(-10f, 0f);
            bRect.sizeDelta = new Vector2(140f, 30f);
            bridgeToggleBg = bRect.GetComponent<Image>();
            bridgeToggleButton = bRect.gameObject.AddComponent<Button>();
            bridgeToggleButton.targetGraphic = bridgeToggleBg;
            bridgeToggleButton.onClick.AddListener(OnClickToggleBridge);
            bridgeToggleText = CreateText("Text", bRect, "Bridge AI: Local", 11, FontStyle.Bold, ColTextMain, TextAnchor.MiddleCenter);
            Stretch(bridgeToggleText.rectTransform, 4f);
        }

        // ==================== LEFT PANEL ====================

        private void BuildLeftPanel(RectTransform parent)
        {
            RectTransform panel = CreatePanel("LeftPanel", parent, ColPanelBg);
            panel.anchorMin = new Vector2(0f, 0f);
            panel.anchorMax = new Vector2(0f, 1f);
            panel.pivot = new Vector2(0f, 0.5f);
            panel.offsetMin = new Vector2(8f, 50f);
            panel.offsetMax = new Vector2(284f, -54f);

            float y = -8f;

            // Section 1: 6 Joint Sliders + SPEED
            y = AddSectionHeader(panel, "ĐIỀU KHIỂN 6 KHỚP (J1–J6) & SPEED", y);

            string[] jointNames = { "J1 Đế", "J2 Vai", "J3 Khuỷu", "J4 Xoay", "J5 Cổ tay", "J6 Kẹp" };
            for (int i = 0; i < 6; i++)
            {
                int idx = i;
                (Slider sl, Text valText) = CreateSliderRow(panel, jointNames[i], 0, 180, 90, y,
                    v => OnJointSliderChanged(idx, Mathf.RoundToInt(v)));
                jointSliders[i] = sl;
                jointValueTexts[i] = valText;
                y -= 28f;
            }

            (speedSlider, speedValueText) = CreateSliderRow(panel, "SPEED", 1, 180, 180, y,
                v => OnSpeedSliderChanged(Mathf.RoundToInt(v)));
            y -= 34f;

            // Section 2: 4 Sorting Bins
            y = AddSectionHeader(panel, "BỘ ĐẾM 4 Ô PHÂN LOẠI", y);

            (string Title, Color Accent)[] binMeta =
            {
                ("Ô 1 · Vuông (Đỏ/Trắng)", new Color(0.88f, 0.37f, 0.82f, 1f)),
                ("Ô 2 · Tam giác (Đỏ/Trắng)", new Color(0.35f, 0.84f, 0.25f, 1f)),
                ("Ô 3 · Chữ nhật (4 màu)", new Color(1.00f, 0.71f, 0.16f, 1f)),
                ("Ô 4 · Trụ tròn (X.Lá/Trắng)", new Color(0.22f, 0.65f, 1.00f, 1f))
            };

            for (int i = 0; i < 4; i++)
            {
                RectTransform row = CreatePanel("BinRow" + i, panel, ColCardBg);
                SetTopStretch(row, 8f, 8f, y, 30f);

                RectTransform bar = CreatePanel("Accent", row, binMeta[i].Accent);
                bar.anchorMin = new Vector2(0f, 0f);
                bar.anchorMax = new Vector2(0f, 1f);
                bar.pivot = new Vector2(0f, 0.5f);
                bar.sizeDelta = new Vector2(5f, 0f);

                Text lbl = CreateText("Name", row, binMeta[i].Title, 11, FontStyle.Bold, ColTextMain, TextAnchor.MiddleLeft);
                lbl.rectTransform.anchorMin = new Vector2(0f, 0f);
                lbl.rectTransform.anchorMax = new Vector2(0.62f, 1f);
                lbl.rectTransform.offsetMin = new Vector2(10f, 0f);
                lbl.rectTransform.offsetMax = new Vector2(0f, 0f);

                Text cnt = CreateText("Count", row, "Đúng: 0 | Sai: 0", 11, FontStyle.Bold, ColAccentCyan, TextAnchor.MiddleRight);
                cnt.rectTransform.anchorMin = new Vector2(0.58f, 0f);
                cnt.rectTransform.anchorMax = new Vector2(1f, 1f);
                cnt.rectTransform.offsetMin = new Vector2(0f, 0f);
                cnt.rectTransform.offsetMax = new Vector2(-8f, 0f);
                binCountTexts[i] = cnt;

                y -= 34f;
            }

            y -= 4f;

            // Section 3: TCP Telemetry & Hotkeys
            y = AddSectionHeader(panel, "TỌA ĐỘ TCP & PHÍM TẮT", y);

            RectTransform tcpCard = CreatePanel("TcpCard", panel, ColCardBg);
            SetTopStretch(tcpCard, 8f, 8f, y, 42f);
            tcpReadoutText = CreateText("TcpText", tcpCard, "TCP: (30.0, 44.0) cm | Z=0.0 cm | R=22.0 cm", 11, FontStyle.Normal, ColTextMain, TextAnchor.MiddleLeft);
            Stretch(tcpReadoutText.rectTransform, 6f);
            y -= 48f;

            RectTransform keyCard = CreatePanel("HotkeyCard", panel, ColCardBg);
            SetTopStretch(keyCard, 8f, 8f, y, 76f);
            Text keys = CreateText(
                "Hotkeys",
                keyCard,
                "A/D: J1 Đế  |  W/S: J2 Vai  |  Q/E: J3 Khuỷu\n" +
                "R/F: J4 Xoay ngang  |  Z/C: J5 Gập lên  |  Space: Kẹp\n" +
                "H: Về HOME  |  Esc: E-STOP  |  Gamepad PS2\n" +
                "Chuột phải: Xoay  |  Cuộn: Zoom  |  Giữa: Pan",
                10, FontStyle.Normal, ColTextMuted, TextAnchor.UpperLeft);
            Stretch(keys.rectTransform, 6f);
        }

        // ==================== RIGHT PANEL ====================

        private void BuildRightPanel(RectTransform parent)
        {
            RectTransform panel = CreatePanel("RightPanel", parent, ColPanelBg);
            panel.anchorMin = new Vector2(1f, 0f);
            panel.anchorMax = new Vector2(1f, 1f);
            panel.pivot = new Vector2(1f, 0.5f);
            panel.offsetMin = new Vector2(-324f, 50f);
            panel.offsetMax = new Vector2(-8f, -54f);

            float y = -8f;

            // Section 1: OV5647 PiP (320x240 -> 240x180 display box keeping exact 4:3)
            pipHeaderText = CreateText("PipHeader", panel, "OV5647 PiP (320×240) · 0 FPS · Nội bộ", 11, FontStyle.Bold, ColAccentCyan, TextAnchor.MiddleLeft);
            SetTopStretch(pipHeaderText.rectTransform, 10f, 10f, y, 20f);
            y -= 22f;

            RectTransform pipFrame = CreatePanel("PipFrame", panel, new Color(0.02f, 0.03f, 0.05f, 1f));
            pipFrame.anchorMin = new Vector2(0.5f, 1f);
            pipFrame.anchorMax = new Vector2(0.5f, 1f);
            pipFrame.pivot = new Vector2(0.5f, 1f);
            pipFrame.anchoredPosition = new Vector2(0f, y);
            pipFrame.sizeDelta = new Vector2(248f, 186f);

            var rawGo = new GameObject("PipRawImage");
            rawGo.layer = 5;
            rawGo.transform.SetParent(pipFrame, false);
            pipRawImage = rawGo.AddComponent<RawImage>();
            pipRawImage.color = Color.white;
            Stretch(pipRawImage.rectTransform, 4f);

            var overlayGo = new GameObject("PipOverlayLabels");
            overlayGo.layer = 5;
            overlayGo.transform.SetParent(pipRawImage.rectTransform, false);
            pipOverlayRoot = overlayGo.AddComponent<RectTransform>();
            Stretch(pipOverlayRoot, 0f);
            overlayGo.AddComponent<RectMask2D>();

            for (int i = 0; i < 12; i++)
            {
                RectTransform tag = CreatePanel("DetTag" + i, pipOverlayRoot, new Color(0.03f, 0.05f, 0.09f, 0.84f));
                tag.anchorMin = Vector2.zero;
                tag.anchorMax = Vector2.zero;
                tag.pivot = new Vector2(0.5f, 0.5f);
                tag.sizeDelta = new Vector2(54f, 13f);
                Text txt = CreateText("Txt", tag, "", 8, FontStyle.Bold, Color.white, TextAnchor.MiddleCenter);
                Stretch(txt.rectTransform, 1f);
                tag.gameObject.SetActive(false);
                pipLabels.Add((tag, tag.GetComponent<Image>(), txt));
            }
            y -= 190f;

            pipStatusText = CreateText("PipStatus", panel, "Phát hiện: 0 khối | Homography C1–C4", 10, FontStyle.Normal, ColTextMuted, TextAnchor.MiddleLeft);
            SetTopStretch(pipStatusText.rectTransform, 10f, 10f, y, 18f);
            y -= 22f;

            // Section 2: Vietnamese Voice 13-intent UI
            y = AddSectionHeader(panel, "GIỌNG NÓI TIẾNG VIỆT (13 LỆNH)", y);

            RectTransform voiceRow = CreateEmpty("VoiceInputRow", panel);
            SetTopStretch(voiceRow, 8f, 8f, y, 26f);
            voiceInputField = CreateInputField("VoiceInput", voiceRow, "Nhập câu lệnh (vd: Gắp khối vuông màu đỏ)...");
            voiceInputField.GetComponent<RectTransform>().anchorMin = new Vector2(0f, 0f);
            voiceInputField.GetComponent<RectTransform>().anchorMax = new Vector2(1f, 1f);
            voiceInputField.GetComponent<RectTransform>().offsetMin = Vector2.zero;
            voiceInputField.GetComponent<RectTransform>().offsetMax = new Vector2(-56f, 0f);
            voiceInputField.onSubmit.AddListener(_ => OnSubmitVoiceInput());

            Button voiceSend = CreateInlineButton("BtnVoiceSend", voiceRow, "Gửi", ColAccentBlue, OnSubmitVoiceInput);
            RectTransform vsr = voiceSend.GetComponent<RectTransform>();
            vsr.anchorMin = new Vector2(1f, 0f);
            vsr.anchorMax = new Vector2(1f, 1f);
            vsr.pivot = new Vector2(1f, 0.5f);
            vsr.sizeDelta = new Vector2(52f, 0f);
            y -= 30f;

            // Quick voice command buttons (2 rows x 3 columns)
            (string Label, string Phrase, Color Col)[] quickCmds =
            {
                ("Phân loại tất cả", "Robot phân loại tất cả", ColBtnGreen),
                ("Gắp vuông đỏ", "Gắp khối vuông màu đỏ", ColAccentBlue),
                ("Về gốc HOME", "Robot về vị trí gốc", ColBtnDark),
                ("Quay sang trái", "Quay sang trái", ColBtnDark),
                ("Mở kẹp ra", "Mở kẹp ra", ColBtnDark),
                ("Test Nhiễu nền", "Một hai ba bốn năm sáu", ColBtnAmber)
            };

            for (int r = 0; r < 2; r++)
            {
                RectTransform qRow = CreateEmpty("QuickVoiceRow" + r, panel);
                SetTopStretch(qRow, 8f, 8f, y, 24f);
                for (int c = 0; c < 3; c++)
                {
                    var item = quickCmds[r * 3 + c];
                    Button qb = CreateInlineButton("QVoice_" + r + "_" + c, qRow, item.Label, item.Col,
                        () => ExecuteQuickVoice(item.Phrase));
                    RectTransform qr = qb.GetComponent<RectTransform>();
                    qr.anchorMin = new Vector2(c / 3f, 0f);
                    qr.anchorMax = new Vector2((c + 1) / 3f, 1f);
                    qr.offsetMin = new Vector2(c == 0 ? 0f : 2f, 0f);
                    qr.offsetMax = new Vector2(c == 2 ? 0f : -2f, 0f);
                    qb.GetComponentInChildren<Text>().fontSize = 10;
                }
                y -= 27f;
            }

            voiceStatusText = CreateText("VoiceStatus", panel, "Voice: Sẵn sàng (ngưỡng conf >= 0.65)", 10, FontStyle.Normal, ColTextMuted, TextAnchor.MiddleLeft);
            SetTopStretch(voiceStatusText.rectTransform, 10f, 10f, y, 18f);
            y -= 22f;

            // Section 3: UART2 Terminal (main.c)
            y = AddSectionHeader(panel, "TERMINAL UART2 (STM32 main.c)", y);

            RectTransform uartRow = CreateEmpty("UartInputRow", panel);
            SetTopStretch(uartRow, 8f, 8f, y, 26f);
            uartInputField = CreateInputField("UartInput", uartRow, "PING | STATUS | HOME | OFF | SPEED 10 | ALL ...");
            uartInputField.GetComponent<RectTransform>().anchorMin = new Vector2(0f, 0f);
            uartInputField.GetComponent<RectTransform>().anchorMax = new Vector2(1f, 1f);
            uartInputField.GetComponent<RectTransform>().offsetMin = Vector2.zero;
            uartInputField.GetComponent<RectTransform>().offsetMax = new Vector2(-56f, 0f);
            uartInputField.onSubmit.AddListener(_ => OnSubmitUartInput());

            Button uartSend = CreateInlineButton("BtnUartSend", uartRow, "Gửi", ColBtnDark, OnSubmitUartInput);
            RectTransform usr = uartSend.GetComponent<RectTransform>();
            usr.anchorMin = new Vector2(1f, 0f);
            usr.anchorMax = new Vector2(1f, 1f);
            usr.pivot = new Vector2(1f, 0.5f);
            usr.sizeDelta = new Vector2(52f, 0f);
            y -= 30f;

            // Scrollable log box occupying remaining height of right panel
            RectTransform logBox = CreatePanel("UartLogBox", panel, new Color(0.03f, 0.05f, 0.08f, 0.96f));
            logBox.anchorMin = new Vector2(0f, 0f);
            logBox.anchorMax = new Vector2(1f, 1f);
            logBox.offsetMin = new Vector2(8f, 8f);
            logBox.offsetMax = new Vector2(-8f, y);

            uartScrollRect = logBox.gameObject.AddComponent<ScrollRect>();
            uartScrollRect.horizontal = false;
            uartScrollRect.vertical = true;
            uartScrollRect.movementType = ScrollRect.MovementType.Clamped;
            logBox.gameObject.AddComponent<RectMask2D>();

            RectTransform content = CreateEmpty("LogContent", logBox);
            content.anchorMin = new Vector2(0f, 1f);
            content.anchorMax = new Vector2(1f, 1f);
            content.pivot = new Vector2(0.5f, 1f);
            content.anchoredPosition = Vector2.zero;
            content.sizeDelta = new Vector2(0f, 120f);

            var vlg = content.gameObject.AddComponent<VerticalLayoutGroup>();
            vlg.padding = new RectOffset(6, 6, 4, 4);
            vlg.childControlWidth = true;
            vlg.childControlHeight = true;
            vlg.childForceExpandWidth = true;
            vlg.childForceExpandHeight = false;

            var fitter = content.gameObject.AddComponent<ContentSizeFitter>();
            fitter.verticalFit = ContentSizeFitter.FitMode.PreferredSize;

            uartLogText = CreateText("LogText", content, "", 10, FontStyle.Normal, new Color(0.76f, 0.94f, 0.80f, 1f), TextAnchor.UpperLeft);
            uartLogText.horizontalOverflow = HorizontalWrapMode.Wrap;
            uartLogText.verticalOverflow = VerticalWrapMode.Overflow;

            uartScrollRect.viewport = logBox;
            uartScrollRect.content = content;
        }

        // ==================== BOTTOM SUBTITLE BAR ====================

        private void BuildBottomSubtitleBar(RectTransform parent)
        {
            RectTransform bar = CreatePanel("BottomSubtitleBar", parent, ColTopBarBg);
            bar.anchorMin = new Vector2(0f, 0f);
            bar.anchorMax = new Vector2(1f, 0f);
            bar.pivot = new Vector2(0.5f, 0f);
            bar.offsetMin = new Vector2(8f, 6f);
            bar.offsetMax = new Vector2(-8f, 44f);
            subtitleBarBg = bar.GetComponent<Image>();

            RectTransform spkBadge = CreatePanel("SpeakerBadge", bar, new Color(0.14f, 0.30f, 0.52f, 1f));
            SetRect(spkBadge, 8f, 0f, 148f, 26f, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f));
            Text spkTxt = CreateText("Txt", spkBadge, "MAX98357A · 4Ω 3W", 11, FontStyle.Bold, Color.white, TextAnchor.MiddleCenter);
            Stretch(spkTxt.rectTransform, 2f);

            subtitleText = CreateText("SubtitleText", bar, "Robot trả lời: Sẵn sàng nhận lệnh giọng nói tiếng Việt (13 lệnh).", 13, FontStyle.Bold, ColTextMain, TextAnchor.MiddleLeft);
            subtitleText.rectTransform.anchorMin = new Vector2(0f, 0f);
            subtitleText.rectTransform.anchorMax = new Vector2(1f, 1f);
            subtitleText.rectTransform.offsetMin = new Vector2(166f, 0f);
            subtitleText.rectTransform.offsetMax = new Vector2(-176f, 0f);

            RectTransform muteRect = CreatePanel("MuteBadge", bar, new Color(0.14f, 0.42f, 0.25f, 1f));
            muteRect.anchorMin = new Vector2(1f, 0.5f);
            muteRect.anchorMax = new Vector2(1f, 0.5f);
            muteRect.pivot = new Vector2(1f, 0.5f);
            muteRect.anchoredPosition = new Vector2(-8f, 0f);
            muteRect.sizeDelta = new Vector2(160f, 26f);
            muteBadgeBg = muteRect.GetComponent<Image>();
            muteBadgeText = CreateText("Txt", muteRect, "MIC: SẴN SÀNG", 11, FontStyle.Bold, Color.white, TextAnchor.MiddleCenter);
            Stretch(muteBadgeText.rectTransform, 2f);
        }

        // ==================== REFRESH LOGIC ====================

        private void RefreshTopBar()
        {
            if (machine != null && statusBadgeBg != null && statusBadgeText != null)
            {
                (string label, Color col) = machine.Safety switch
                {
                    SafetyState.EmergencyStopped => ("E-STOP", ColBtnRed),
                    SafetyState.AwaitingArm => ("CHỜ ARM", ColBtnAmber),
                    _ => machine.IsBusy ? ("ĐANG CHẠY", ColAccentBlue) : ("SẴN SÀNG", ColBtnGreen)
                };
                statusBadgeText.text = label;
                statusBadgeBg.color = col;
            }

            if (orbitCamera != null)
            {
                int active = (int)orbitCamera.ActivePreset;
                for (int i = 0; i < presetButtonBgs.Length; i++)
                {
                    if (presetButtonBgs[i] != null)
                        presetButtonBgs[i].color = i == active ? ColAccentBlue : ColBtnDark;
                }
            }

            if (pi5SyncBg != null && pi5SyncText != null && pi5SyncClient != null)
            {
                if (!pi5SyncClient.SyncEnabled)
                {
                    pi5SyncBg.color = ColBtnDark;
                    pi5SyncText.text = "Pi 5 Sync: OFF";
                }
                else if (pi5SyncClient.IsConnected)
                {
                    pi5SyncBg.color = ColBtnGreen;
                    pi5SyncText.text = $"Pi 5 LIVE {pi5SyncClient.LastFps:F0}fps";
                }
                else
                {
                    pi5SyncBg.color = ColBtnAmber;
                    pi5SyncText.text = "Pi 5 Đang nối...";
                }
            }

            if (bridgeToggleBg != null && bridgeToggleText != null)
            {
                bool live = wristCamera != null && wristCamera.UseLiveBridge;
                bool connected = bridgeClient != null && bridgeClient.IsConnected;
                if (!live)
                {
                    bridgeToggleBg.color = ColBtnDark;
                    bridgeToggleText.text = "Bridge AI: Local";
                }
                else if (connected)
                {
                    bridgeToggleBg.color = ColBtnGreen;
                    bridgeToggleText.text = "Bridge: HTTP 8765 ON";
                }
                else
                {
                    bridgeToggleBg.color = ColBtnAmber;
                    bridgeToggleText.text = "Bridge: 8765 OFF";
                }
            }
        }

        private void RefreshJointsAndBins()
        {
            if (machine == null || !machine.IsConfigured) return;

            bool piLive = pi5SyncClient != null && pi5SyncClient.SyncEnabled && pi5SyncClient.IsConnected;
            Stm32Snapshot snap = machine.ProtocolSnapshot();
            suppressSliderEvents = true;
            for (int i = 0; i < 6; i++)
            {
                int angle = piLive
                    ? pi5SyncClient.LastRawServoAngles[i]
                    : (snap.PwmEnabled(i) ? snap.Current[i] : RobotConfig.JointToServo(i, machine.Arm.Pose[i]));
                if (jointSliders[i] != null) jointSliders[i].value = angle;
                if (jointValueTexts[i] != null)
                    jointValueTexts[i].text = piLive
                        ? $"{angle}° (PI5)"
                        : (snap.PwmEnabled(i) ? $"{angle}°" : $"{angle}° (OFF)");
            }
            if (speedSlider != null) speedSlider.value = snap.Speed;
            if (speedValueText != null) speedValueText.text = $"{snap.Speed}°/t";
            suppressSliderEvents = false;

            for (int i = 0; i < 4 && i < machine.Bins.Count; i++)
            {
                SortingBinSensor bin = machine.Bins[i];
                if (binCountTexts[i] != null && bin != null)
                    binCountTexts[i].text = $"Đúng: {bin.Correct} | Sai: {bin.Incorrect}";
            }

            if (tcpReadoutText != null && machine.Arm != null && machine.Arm.Tcp != null)
            {
                Vector3 tcp = machine.Arm.Tcp.position;
                Vector2 xy = RobotConfig.WorldToDrawing(tcp);
                float r = RobotConfig.Radius(tcp) * 100f;
                tcpReadoutText.text = piLive
                    ? $"TCP: ({xy.x:F1}, {xy.y:F1}) cm | Z={tcp.y * 100f:F1} cm | R={r:F1} cm\n" +
                      $"ĐỒNG BỘ PI 5: {pi5SyncClient.StatusSummary}"
                    : $"TCP: ({xy.x:F1}, {xy.y:F1}) cm | Z={tcp.y * 100f:F1} cm | R={r:F1} cm\n" +
                      $"Trạng thái: {machine.State} | PWM: {(snap.PwmEnabled(0) ? "BẬT" : "TẮT")}";
            }
        }

        private void RefreshVisionPip()
        {
            if (wristCamera == null) return;
            if (pipRawImage != null && wristCamera.DisplayTexture != null && pipRawImage.texture != wristCamera.DisplayTexture)
                pipRawImage.texture = wristCamera.DisplayTexture;

            if (pipHeaderText != null)
                pipHeaderText.text = $"OV5647 PiP · {wristCamera.MeasuredFps:F0} FPS · {wristCamera.ActiveModeLabel}";

            IReadOnlyList<VisionDetection> dets = wristCamera.Detections;
            if (pipStatusText != null)
            {
                string hom = wristCamera.HasHomography ? "C1–C4 OK" : "chờ C1–C4";
                string stale = wristCamera.IsResultStale ? " [CŨ]" : "";
                string sampleCoord = "";
                if (dets.Count > 0)
                {
                    VisionDetection nearest = dets[0];
                    float bestD = float.MaxValue;
                    for (int k = 0; k < dets.Count; k++)
                    {
                        float dx = dets[k].CenterPx.x - WristCameraController.ImageWidth * 0.5f;
                        float dy = dets[k].CenterPx.y - WristCameraController.ImageHeight * 0.5f;
                        float d2 = dx * dx + dy * dy;
                        if (d2 < bestD) { bestD = d2; nearest = dets[k]; }
                    }
                    if (nearest.HasTableCm)
                        sampleCoord = $" | {nearest.Shape}:{nearest.Color} ({nearest.TableCm.x:F1},{nearest.TableCm.y:F1})cm";
                }
                pipStatusText.text = $"Phát hiện: {dets.Count} khối | {hom}{stale}{sampleCoord}";
            }

            if (pipOverlayRoot == null) return;
            Rect container = pipOverlayRoot.rect;
            float w = container.width > 1f ? container.width : 240f;
            float h = container.height > 1f ? container.height : 180f;

            var placedRects = new List<Rect>(dets.Count);
            for (int i = 0; i < pipLabels.Count; i++)
            {
                var slot = pipLabels[i];
                if (i >= dets.Count)
                {
                    if (slot.Root.gameObject.activeSelf) slot.Root.gameObject.SetActive(false);
                    continue;
                }
                VisionDetection d = dets[i];
                slot.Root.gameObject.SetActive(true);
                float cx = Mathf.Clamp01(d.CenterPx.x / WristCameraController.ImageWidth) * w;
                // Keep labels inset from all 4 PiP borders (6 px margin) and away from center tray caption
                bool upperHalf = d.CenterPx.y < WristCameraController.ImageHeight * 0.5f;
                float edgeY = upperHalf
                    ? (1f - d.BboxPx.yMin / WristCameraController.ImageHeight) * h + 10f
                    : (1f - d.BboxPx.yMax / WristCameraController.ImageHeight) * h - 10f;

                float tagW = 52f;
                float tagH = 13f;
                const float marginX = 6f;
                const float marginY = 6f;
                float x = Mathf.Clamp(cx, tagW * 0.5f + marginX, w - tagW * 0.5f - marginX);
                float y = Mathf.Clamp(edgeY, tagH * 0.5f + marginY, h - tagH * 0.5f - marginY);

                // Simple vertical nudge if overlapping an already placed tag
                for (int attempt = 0; attempt < 3; attempt++)
                {
                    var candidate = new Rect(x - tagW * 0.5f, y - tagH * 0.5f, tagW, tagH);
                    bool collides = false;
                    for (int p = 0; p < placedRects.Count; p++)
                    {
                        if (placedRects[p].Overlaps(candidate)) { collides = true; break; }
                    }
                    if (!collides) break;
                    y = Mathf.Clamp(y + (upperHalf ? 14f : -14f), tagH * 0.5f + marginY, h - tagH * 0.5f - marginY);
                }

                placedRects.Add(new Rect(x - tagW * 0.5f, y - tagH * 0.5f, tagW, tagH));
                slot.Root.anchoredPosition = new Vector2(x, y);
                slot.Label.color = WristCameraController.ShapeHudColor(d.Shape);
                slot.Label.text = $"{ShortShape(d.Shape)}:{ShortColor(d.Color)}";
            }
        }

        private void RefreshSubtitleBar()
        {
            if (speechFeedback == null) return;
            if (subtitleText != null)
            {
                subtitleText.text = "Robot trả lời: " + speechFeedback.CurrentSubtitle;
                subtitleText.color = speechFeedback.LastSubtitleIsError
                    ? new Color(1.0f, 0.78f, 0.35f, 1f)
                    : ColTextMain;
            }
            if (muteBadgeBg != null && muteBadgeText != null)
            {
                bool speaking = speechFeedback.IsSpeaking;
                muteBadgeBg.color = speaking ? ColBtnAmber : new Color(0.14f, 0.42f, 0.25f, 1f);
                muteBadgeText.text = speaking ? "MIC: KHÓA (ĐANG NÓI)" : "MIC: SẴN SÀNG";
            }
        }

        // ==================== EVENT HANDLERS ====================

        private void OnClickEStop()
        {
            if (machine == null) return;
            CommandResult r = machine.TriggerEStop();
            AppendTerminalLine($"[SAFETY] E-STOP -> {r}");
            speechFeedback?.SpeakEStop("Đã kích hoạt DỪNG KHẨN CẤP.");
            RefreshAllDisplays();
        }

        private void OnClickReleaseEStop()
        {
            if (machine == null) return;
            CommandResult r = machine.ReleaseEStop();
            AppendTerminalLine($"[SAFETY] Nhả E-STOP -> {r}");
            if (r == CommandResult.Accepted)
                speechFeedback?.SpeakConfirm("Đã nhả E-STOP. Vui lòng bấm ARM để vận hành.");
            RefreshAllDisplays();
        }

        private void OnClickArm()
        {
            if (machine == null) return;
            CommandResult r = machine.ArmSystem();
            AppendTerminalLine($"[SAFETY] ARM -> {r}");
            if (r == CommandResult.Accepted)
                speechFeedback?.SpeakConfirm("Hệ thống đã ARM, sẵn sàng nhận lệnh.");
            else
                speechFeedback?.SpeakWarning("Không thể ARM ở trạng thái hiện tại.");
            RefreshAllDisplays();
        }

        private void OnClickResetTray()
        {
            if (machine == null || machine.Spawner == null) return;
            resetSeedCounter++;
            machine.Spawner.ResetTray(resetSeedCounter);
            AppendTerminalLine($"[TRAY] Reset khay (seed={resetSeedCounter}) — 10 khối.");
            speechFeedback?.SpeakConfirm("Đã đặt lại 10 khối trên khay gắp.");
            RefreshAllDisplays();
        }

        private void OnClickCameraPreset(CameraViewPreset preset)
        {
            orbitCamera?.ApplyPreset(preset);
            RefreshTopBar();
        }

        private void OnClickTogglePi5Sync()
        {
            if (pi5SyncClient == null) return;
            pi5SyncClient.ToggleSync();
            AppendTerminalLine("[PI5 TWIN] " + pi5SyncClient.StatusSummary);
            RefreshTopBar();
        }

        private void HandlePi5SyncChanged(bool connected, string status)
        {
            AppendTerminalLine("[PI5 TWIN] " + status);
            RefreshTopBar();
        }

        private void OnClickToggleFullscreen()
        {
            if (Screen.fullScreenMode == FullScreenMode.Windowed)
            {
                Resolution native = Screen.currentResolution;
                Screen.SetResolution(native.width, native.height, FullScreenMode.FullScreenWindow);
            }
            else
            {
                Screen.SetResolution(1280, 720, FullScreenMode.Windowed);
            }
        }

        private void OnClickToggleBridge()
        {
            bool next = wristCamera == null || !wristCamera.UseLiveBridge;
            if (wristCamera != null) wristCamera.UseLiveBridge = next;
            if (voiceRouter != null) voiceRouter.UseLiveBridge = next;
            if (next && bridgeClient != null)
            {
                bridgeClient.CheckHealth((h, err) =>
                {
                    if (h != null && h.ok)
                        AppendTerminalLine($"[BRIDGE] Đã kết nối 127.0.0.1:8765 (Vision={h.vision?.mode}, Voice={h.voice?.mode})");
                    else
                        AppendTerminalLine($"[BRIDGE] 127.0.0.1:8765 chưa chạy ({err}) — tự fallback nội bộ.");
                    RefreshTopBar();
                });
            }
            else
            {
                AppendTerminalLine("[BRIDGE] Chuyển sang chế độ Nội bộ (Offline 100%).");
            }
            RefreshTopBar();
        }

        private void OnJointSliderChanged(int jointIdx, int angle)
        {
            if (suppressSliderEvents || machine == null || !machine.IsConfigured) return;
            if (machine.Safety != SafetyState.Armed || machine.IsBusy) return;
            string cmd = $"{jointIdx + 1} {Mathf.Clamp(angle, 0, 180)}\n";
            machine.SubmitUart(Encoding.ASCII.GetBytes(cmd));
        }

        private void OnSpeedSliderChanged(int speed)
        {
            if (suppressSliderEvents || machine == null || !machine.IsConfigured) return;
            if (machine.IsBusy) return;
            string cmd = $"SPEED {Mathf.Clamp(speed, 1, 180)}\n";
            machine.SubmitUart(Encoding.ASCII.GetBytes(cmd));
        }

        private void OnSubmitVoiceInput()
        {
            if (voiceInputField == null || voiceRouter == null) return;
            string phrase = voiceInputField.text;
            if (string.IsNullOrWhiteSpace(phrase)) return;
            voiceRouter.SubmitTextCommand(phrase);
            voiceInputField.text = string.Empty;
        }

        private void ExecuteQuickVoice(string phrase)
        {
            voiceRouter?.SubmitTextCommand(phrase);
        }

        private void OnSubmitUartInput()
        {
            if (uartInputField == null || machine == null) return;
            string cmd = uartInputField.text?.Trim();
            if (string.IsNullOrEmpty(cmd)) return;
            AppendTerminalLine($"TX > {cmd}");
            CommandResult res = machine.SubmitUart(Encoding.ASCII.GetBytes(cmd + "\n"));
            if (res != CommandResult.Accepted)
                AppendTerminalLine($"[UART] Bị từ chối: {res}");
            uartInputField.text = string.Empty;
        }

        private void HandleUartReply(string reply)
        {
            if (!string.IsNullOrWhiteSpace(reply))
                AppendTerminalLine("RX < " + reply.Trim());
        }

        private void HandleMachineLog(string msg)
        {
            if (!string.IsNullOrWhiteSpace(msg))
                AppendTerminalLine("[SIM] " + msg.Trim());
        }

        private void HandleStateChanged(PickPlaceState state)
        {
            AppendTerminalLine($"[STATE] {state}");
            RefreshTopBar();
        }

        private void HandleVoiceProcessed(VoiceParseResult parsed, CommandResult exec, string reply)
        {
            if (voiceStatusText != null)
            {
                string tag = parsed.Accepted ? "OK" : "TỪ CHỐI";
                voiceStatusText.text = $"[{tag}] {parsed.Intent} ({parsed.Shape}/{parsed.Color}) conf={parsed.IntentConfidence:F2}";
                voiceStatusText.color = parsed.Accepted ? new Color(0.45f, 0.95f, 0.58f, 1f) : new Color(1.0f, 0.72f, 0.32f, 1f);
            }
            AppendTerminalLine($"[VOICE] \"{parsed.RawText}\" -> {parsed.Intent} ({parsed.Note}) | {exec}");
            RefreshSubtitleBar();
        }

        private void HandleSubtitleChanged(string subtitle, bool isError) => RefreshSubtitleBar();
        private void HandleSpeakingStateChanged(bool isSpeaking) => RefreshSubtitleBar();

        private void HandleBridgeConnectionChanged(bool connected, string status)
        {
            AppendTerminalLine("[BRIDGE] " + status);
            RefreshTopBar();
        }

        public void AppendTerminalLine(string line)
        {
            terminalLines.Add(line);
            if (terminalLines.Count > 60) terminalLines.RemoveAt(0);
            if (uartLogText != null)
            {
                uartLogText.text = string.Join("\n", terminalLines);
                if (uartScrollRect != null)
                {
                    Canvas.ForceUpdateCanvases();
                    uartScrollRect.verticalNormalizedPosition = 0f;
                }
            }
        }

        // ==================== UI PRIMITIVE HELPERS ====================

        private float AddSectionHeader(RectTransform parent, string title, float y)
        {
            Text hdr = CreateText("Hdr_" + title, parent, title, 11, FontStyle.Bold, ColAccentCyan, TextAnchor.MiddleLeft);
            SetTopStretch(hdr.rectTransform, 10f, 10f, y, 18f);
            return y - 22f;
        }

        private (Slider, Text) CreateSliderRow(RectTransform parent, string label, float min, float max, float initial, float y, Action<float> onChanged)
        {
            RectTransform row = CreateEmpty("Row_" + label, parent);
            SetTopStretch(row, 8f, 8f, y, 24f);

            Text lbl = CreateText("Lbl", row, label, 11, FontStyle.Bold, ColTextMain, TextAnchor.MiddleLeft);
            lbl.rectTransform.anchorMin = new Vector2(0f, 0f);
            lbl.rectTransform.anchorMax = new Vector2(0f, 1f);
            lbl.rectTransform.pivot = new Vector2(0f, 0.5f);
            lbl.rectTransform.sizeDelta = new Vector2(64f, 0f);

            // Slider container
            var sliderGo = new GameObject("Slider_" + label);
            sliderGo.layer = 5;
            sliderGo.transform.SetParent(row, false);
            RectTransform sr = sliderGo.AddComponent<RectTransform>();
            sr.anchorMin = new Vector2(0f, 0f);
            sr.anchorMax = new Vector2(1f, 1f);
            sr.offsetMin = new Vector2(66f, 4f);
            sr.offsetMax = new Vector2(-62f, -4f);

            RectTransform bg = CreatePanel("Background", sr, new Color(0.18f, 0.24f, 0.34f, 1f));
            bg.anchorMin = new Vector2(0f, 0.3f);
            bg.anchorMax = new Vector2(1f, 0.7f);
            bg.offsetMin = Vector2.zero;
            bg.offsetMax = Vector2.zero;

            RectTransform fillArea = CreateEmpty("FillArea", sr);
            Stretch(fillArea, 0f);
            RectTransform fill = CreatePanel("Fill", fillArea, ColAccentBlue);
            fill.anchorMin = new Vector2(0f, 0.3f);
            fill.anchorMax = new Vector2(0f, 0.7f);
            fill.offsetMin = Vector2.zero;
            fill.offsetMax = Vector2.zero;

            RectTransform handleArea = CreateEmpty("HandleArea", sr);
            Stretch(handleArea, 0f);
            RectTransform handle = CreatePanel("Handle", handleArea, ColTextMain);
            handle.sizeDelta = new Vector2(10f, 16f);

            Slider slider = sliderGo.AddComponent<Slider>();
            slider.minValue = min;
            slider.maxValue = max;
            slider.wholeNumbers = true;
            slider.value = initial;
            slider.fillRect = fill;
            slider.handleRect = handle;
            slider.targetGraphic = handle.GetComponent<Image>();
            slider.direction = Slider.Direction.LeftToRight;
            slider.onValueChanged.AddListener(v => onChanged?.Invoke(v));

            Text val = CreateText("Val", row, $"{initial:F0}°", 10, FontStyle.Normal, ColTextMuted, TextAnchor.MiddleRight);
            val.rectTransform.anchorMin = new Vector2(1f, 0f);
            val.rectTransform.anchorMax = new Vector2(1f, 1f);
            val.rectTransform.pivot = new Vector2(1f, 0.5f);
            val.rectTransform.sizeDelta = new Vector2(58f, 0f);

            return (slider, val);
        }

        private Button CreateActionButton(string name, RectTransform parent, string label, Color color, float x, float width, Action onClick)
        {
            RectTransform rt = CreatePanel(name, parent, color);
            SetRect(rt, x, 0f, width, 30f, new Vector2(0f, 0.5f), new Vector2(0f, 0.5f));
            Button btn = rt.gameObject.AddComponent<Button>();
            btn.targetGraphic = rt.GetComponent<Image>();
            btn.onClick.AddListener(() => onClick?.Invoke());
            Text t = CreateText("Text", rt, label, 11, FontStyle.Bold, Color.white, TextAnchor.MiddleCenter);
            Stretch(t.rectTransform, 2f);
            return btn;
        }

        private Button CreateInlineButton(string name, RectTransform parent, string label, Color color, Action onClick)
        {
            RectTransform rt = CreatePanel(name, parent, color);
            Button btn = rt.gameObject.AddComponent<Button>();
            btn.targetGraphic = rt.GetComponent<Image>();
            btn.onClick.AddListener(() => onClick?.Invoke());
            Text t = CreateText("Text", rt, label, 11, FontStyle.Bold, Color.white, TextAnchor.MiddleCenter);
            Stretch(t.rectTransform, 2f);
            return btn;
        }

        private InputField CreateInputField(string name, RectTransform parent, string placeholderText)
        {
            RectTransform rt = CreatePanel(name, parent, new Color(0.11f, 0.15f, 0.22f, 1f));
            InputField field = rt.gameObject.AddComponent<InputField>();

            Text ph = CreateText("Placeholder", rt, placeholderText, 10, FontStyle.Italic, new Color(0.55f, 0.63f, 0.74f, 0.85f), TextAnchor.MiddleLeft);
            Stretch(ph.rectTransform, 5f);

            Text txt = CreateText("Text", rt, "", 11, FontStyle.Normal, ColTextMain, TextAnchor.MiddleLeft);
            txt.supportRichText = false;
            Stretch(txt.rectTransform, 5f);

            field.textComponent = txt;
            field.placeholder = ph;
            field.targetGraphic = rt.GetComponent<Image>();
            return field;
        }

        private static RectTransform CreateEmpty(string name, RectTransform parent)
        {
            var go = new GameObject(name);
            go.layer = 5;
            go.transform.SetParent(parent, false);
            return go.AddComponent<RectTransform>();
        }

        private static RectTransform CreatePanel(string name, RectTransform parent, Color color)
        {
            var go = new GameObject(name);
            go.layer = 5;
            go.transform.SetParent(parent, false);
            RectTransform rt = go.AddComponent<RectTransform>();
            Image img = go.AddComponent<Image>();
            img.color = color;
            return rt;
        }

        private Text CreateText(string name, RectTransform parent, string text, int fontSize, FontStyle style, Color color, TextAnchor alignment)
        {
            var go = new GameObject(name);
            go.layer = 5;
            go.transform.SetParent(parent, false);
            go.AddComponent<RectTransform>();
            Text t = go.AddComponent<Text>();
            t.font = uiFont;
            t.text = text;
            t.fontSize = fontSize;
            t.fontStyle = style;
            t.color = color;
            t.alignment = alignment;
            t.horizontalOverflow = HorizontalWrapMode.Overflow;
            t.verticalOverflow = VerticalWrapMode.Overflow;
            return t;
        }

        private static void Stretch(RectTransform rt, float pad)
        {
            rt.anchorMin = Vector2.zero;
            rt.anchorMax = Vector2.one;
            rt.offsetMin = new Vector2(pad, pad);
            rt.offsetMax = new Vector2(-pad, -pad);
        }

        private static void SetRect(RectTransform rt, float x, float y, float w, float h, Vector2 anchor, Vector2 pivot)
        {
            rt.anchorMin = anchor;
            rt.anchorMax = anchor;
            rt.pivot = pivot;
            rt.anchoredPosition = new Vector2(x, y);
            rt.sizeDelta = new Vector2(w, h);
        }

        private static string ShortShape(string s) => s switch
        {
            "vuong" => "vuong",
            "tam_giac" => "t.giac",
            "chu_nhat" => "c.nhat",
            "tru_tron" => "tru",
            _ => s ?? "?"
        };

        private static string ShortColor(string c) => c switch
        {
            "do" => "do",
            "vang" => "vang",
            "xanh_la" => "x.la",
            "xanh_duong" => "x.duong",
            "trang" => "trang",
            _ => c ?? "?"
        };

        private static void SetTopStretch(RectTransform rt, float left, float right, float topY, float height)
        {
            rt.anchorMin = new Vector2(0f, 1f);
            rt.anchorMax = new Vector2(1f, 1f);
            rt.pivot = new Vector2(0.5f, 1f);
            rt.offsetMin = new Vector2(left, topY - height);
            rt.offsetMax = new Vector2(-right, topY);
        }
    }
}
