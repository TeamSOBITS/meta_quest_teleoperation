using TMPro;
using UnityEngine;
using UnityEngine.UI;

/// <summary>
/// Head-locked bar under the camera blocks, the same for every robot: a header, then one titled section per topic.
///
///   +------------------------------------------------------------------------------------------+
///   | SOBIT HOME (CONTROL ON)   127.0.0.1   (REC 00:01:05) (connected) [Edit] [<- Robots]          |
///   |------------------------------------------------------------------------------------------|
///   | CONTROL          | VIEW                       | CAMERAS                      | RECORD      |
///   | [x] Control robot| [Blocks]   [First person]  | [x] Left Hand   [x] Head     | [● Record]  |
///   | [ ] Lazy follow  | [x] Robot model [Robot 100%]| [x] Right Hand  [x] Compressed| [Save]      |
///   | [Input: Hand]    | [Hands: 50 %]  [Recenter]  | [Reset layout]               | [Discard]   |
///   |                  | [ ] Passthrough  (hint)    |                              |             |
///   +------------------------------------------------------------------------------------------+
///
/// CONTROL: Control robot (TF + Joy, through a 2 s countdown), Lazy follow, and the Input switch (controller | hand)
/// while hand_retarget runs. VIEW: the camera layout (Blocks | First person, robots with a model), the robot model
/// and its opacity, your hand models' opacity (first person), Recenter (model shown or first person) and
/// Passthrough (also on the selection screen). CAMERAS: one toggle per camera, Compressed images (off = raw topics;
/// reopens the robot screen, as topics cannot be unsubscribed), Reset layout, and for added robots Find cameras and
/// the Joy namespace. RECORD: Record / Save / Discard while a recorder publishes its status (else a note); in setup
/// mode SETUP with Save robot / Cancel. The VLA pill (REC / PLAY ...) shows while a recorder or deploy node
/// publishes (HudBar.Vla.cs). While Joy is published the bar gets an amber outline.
/// </summary>
public partial class HudBar : MonoBehaviour
{
    // Sizes in mm on a canvas at HudTheme.ReferenceDistance.
    const float WidthMm = 5000f, PaddingMm = HudTheme.Padding, GapMm = HudTheme.Gap, OutlineMm = 22f;
    const float HeaderHeightMm = 220f, RowHeightMm = 150f, DividerMm = 4f, EditInsetMm = 30f;
    const float PillWidthMm = 640f;
    // A long robot name shrinks (down to MinNameFontRatio) to this width, so the ROS IP keeps its room.
    const float NameMaxMm = 1300f, MinNameFontRatio = 0.7f;
    const float ChipPadRatio = 1.3f;   // header chips: text + this x body font
    // Sections: fixed widths for CONTROL, VIEW and RECORD; CAMERAS takes the rest. A title row above the controls.
    const float ControlSectionMm = 860f, ViewSectionMm = 1380f, RecordSectionMm = 520f, SectionTitleMm = 90f;
    const float SectionPadMm = GapMm / 2f, SectionGapMm = 2f * SectionPadMm + DividerMm;   // pad, vertical divider, pad
    const float JoyOutlineAlpha = 0.6f, SelectedSegmentAlpha = 0.25f, SaveTint = 0.55f, SectionTitleRatio = 0.8f;
    const int CameraColumns = 2, ControlRows = 3, ViewRows = 4, RecordRows = 3;
    // Space between the lowest camera block and the bar (metres). Blocks are turned to face
    // the eye, which brings their lower outer corners slightly down in view; this gap absorbs it.
    const float GapBelowCamerasM = 0.17f;
    // The bar is always built at this scale (3.5 m wide instead of 5 m); it hangs from the
    // same top edge, so the space below the camera blocks that it frees is given to them
    // (ImageSubscriber.minBottom is lowered by the same amount).
    public const float CompactScale = 0.7f;
    // Width of the built bar and the centre of its bottom control row above its bottom edge (metres,
    // after CompactScale): the status strip takes this spot while the bar is hidden in blocks mode.
    public const float CompactWidthMm = WidthMm * CompactScale;
    public static float BottomRowCentreM => (PaddingMm + RowHeightMm / 2f) * BuiltScale / HudUi.MmPerMetre;
    // The bar is built for the design font sizes and scaled as a whole by the text size, so a larger text
    // size grows the bar (and its columns) with it instead of wrapping labels.
    static float BuiltScale => CompactScale * HudTheme.FontScale;

    // Views move / resize only with control off: arranging them must not move the robot into something.
    const string JoyOnText = "CONTROL ON · VIEWS LOCKED", JoyOffText = "ROBOT PAUSED · EDIT VIEWS";

    ImageSubscriber _images;
    readonly System.Collections.Generic.List<(CameraPanel panel, Toggle toggle)> _cameraToggles = new();

    QuestControllerPublisher _publisher;
    TeleopHud _hud;
    Toggle _modelToggle;
    Button _blocksButton, _firstPersonButton, _recenter, _handsButton, _modelOpacityButton;
    TextMeshProUGUI _fpHint;
    TextMeshProUGUI _ip, _pillText, _joyText;
    Image _pill, _joyChip, _outline;
    bool? _shownConnected, _shownJoy;
    ControlCountdown _countdown;

    // Control on / off from any path: on goes through the countdown, off applies at once.
    public void RequestControl(bool on) => _countdown?.Request(on);
    public ControlCountdown Countdown => _countdown;

    public static HudBar Create(Transform parent, QuestControllerPublisher publisher, ImageSubscriber images, TeleopHud hud)
    {
        int rows = Mathf.Max(ControlRows, ViewRows, CameraRows(images), images.InSetup ? 2 : RecordRows);
        float controlsH = rows * RowHeightMm + (rows - 1) * GapMm;
        float heightMm = PaddingMm + HeaderHeightMm + GapMm + DividerMm + GapMm + SectionTitleMm + GapMm + controlsH + PaddingMm;

        // Top edge just below the lowest point the camera blocks may reach.
        float topY = images.minBottom - GapBelowCamerasM;
        var position = new Vector3(0f, topY - heightMm * BuiltScale / HudUi.MmPerMetre / 2f, HudTheme.ReferenceDistance);

        var root = HudUi.CreateCanvas("HUD Bar", parent, position, new Vector2(WidthMm, heightMm), interactive: true);
        root.localScale *= BuiltScale;
        var bar = root.gameObject.AddComponent<HudBar>();
        bar._publisher = publisher;
        bar._images = images;
        bar._hud = hud;
        hud.ViewChanged += bar.SyncView;
        bar.Build(root, images, hud, heightMm);
        images.VisibilityReset += bar.SyncCameraToggles;
        images.LabelsChanged += bar.SyncCameraToggles;
        return bar;
    }

    // CAMERAS slots: the camera toggles, Compressed images and Reset layout, then Find cameras and the Joy namespace
    // for added robots; two per row.
    static int CameraSlots(ImageSubscriber images) => images.Panels.Count + 2 + (images.Profile.isCustom ? 2 : 0);
    static int CameraRows(ImageSubscriber images) => Mathf.CeilToInt(CameraSlots(images) / (float)CameraColumns);

    // Section columns, in mm from the bar's top-left corner; `Top` is where the first control row starts.
    struct Cursor
    {
        public float TitleTop, Top, Bottom;
        public float ControlX, ViewX, CameraX, RecordX;
        public float ViewHalf, CameraW, CameraColW;

        public static Cursor At(float titleTop, float bottom)
        {
            var c = new Cursor { TitleTop = titleTop, Top = titleTop + SectionTitleMm + GapMm, Bottom = bottom };
            c.ControlX = PaddingMm;
            c.ViewX = c.ControlX + ControlSectionMm + SectionGapMm;
            c.CameraX = c.ViewX + ViewSectionMm + SectionGapMm;
            c.RecordX = WidthMm - PaddingMm - RecordSectionMm;
            c.CameraW = c.RecordX - SectionGapMm - c.CameraX;
            c.ViewHalf = (ViewSectionMm - GapMm) / 2f;
            c.CameraColW = (c.CameraW - (CameraColumns - 1) * GapMm) / CameraColumns;
            return c;
        }

        public float Row(int i) => Top + i * (RowHeightMm + GapMm);
        public float ViewRight => ViewX + ViewHalf + GapMm;
        // Slot i of the camera columns (filled left to right, then down).
        public void CameraSlot(int i, out float left, out float top)
        {
            left = CameraX + (i % CameraColumns) * (CameraColW + GapMm);
            top = Row(i / CameraColumns);
        }
    }

    void Build(RectTransform root, ImageSubscriber images, TeleopHud hud, float heightMm)
    {
        HudUi.Stretch(HudUi.Round(HudUi.Box(root, "Background", HudTheme.Panel), HudTheme.PanelRadius).rectTransform);
        // Ring just outside the bar; its thickness is radius x RingThicknessRatio.
        _outline = HudUi.Ring(HudUi.Box(root, "Outline", Color.clear), OutlineMm / HudUi.RingThicknessRatio);
        HudUi.Stretch(_outline.rectTransform, -OutlineMm);

        var at = Cursor.At(BuildHeader(root, images, hud), heightMm - PaddingMm);
        BuildSections(root, at, images);
        BuildControls(root, at, images, hud);
        BuildView(root, at, images, hud);
        BuildCameraToggles(root, at, images);
        BuildRecord(root, at, images, hud);
        SyncView();
    }

    // Robot name and Joy state chip on the left; ROS IP, VLA pill, connection pill, Edit and Robots (not in setup
    // mode: Cancel leaves it) on the right; then the divider. Returns the top of the section titles.
    float BuildHeader(RectTransform root, ImageSubscriber images, TeleopHud hud)
    {
        float title = HudTheme.TitleFontBase * HudUi.MmPerMetre;
        float body  = HudTheme.BodyFontBase  * HudUi.MmPerMetre;
        float top = PaddingMm;

        string robotName = images.Profile != null ? images.Profile.displayName : "";
        var name = HudUi.Label(root, "Robot", robotName, title, TextAlignmentOptions.Left);
        name.fontStyle = FontStyles.Bold;
        name.textWrappingMode = TextWrappingModes.NoWrap;
        float nameW = Mathf.Min(name.GetPreferredValues(robotName).x, NameMaxMm);
        name.enableAutoSizing = true;
        name.fontSizeMax = name.fontSize;
        name.fontSizeMin = name.fontSize * MinNameFontRatio;
        name.overflowMode = TextOverflowModes.Ellipsis;
        HudUi.Place(name.rectTransform, PaddingMm, top, nameW, HeaderHeightMm);

        float chipH = body * 1.7f;
        (_joyChip, _joyText) = HudUi.Pill(root, "Joy State", "", body, chipH, Color.clear, Color.white, bold: true);
        float chipW = Mathf.Max(_joyText.GetPreferredValues(JoyOnText).x, _joyText.GetPreferredValues(JoyOffText).x,
                                images.InSetup ? _joyText.GetPreferredValues(SetupChipText(images)).x : 0f) + ChipPadRatio * body;
        float chipLeft = PaddingMm + nameW + GapMm;
        HudUi.Place(_joyChip.rectTransform, chipLeft, top + (HeaderHeightMm - chipH) / 2f, chipW, chipH);

        // Robots (back to the selection), Edit, connection pill, the ROS IP (no caption: room for the VLA pill)
        float buttonTop = top + EditInsetMm, buttonH = HeaderHeightMm - 2f * EditInsetMm;
        float right = WidthMm - PaddingMm;
        if (!images.InSetup)
        {
            var back = HudUi.Button(root, "\u2190 Robots", body, _publisher.BackToRobotSelection);
            float backW = ButtonWidth(back, body);
            HudUi.Place((RectTransform)back.transform, right - backW, buttonTop, backW, buttonH);
            right -= backW + GapMm;
        }
        var edit = HudUi.Button(root, "Edit", body, _publisher.OpenIpKeyboard);
        float editW = ButtonWidth(edit, body);
        float editLeft = right - editW;
        HudUi.Place((RectTransform)edit.transform, editLeft, buttonTop, editW, buttonH);

        (_pill, _pillText) = HudUi.Pill(root, "Status", "", body, chipH, Color.clear, Color.white);
        float pillW = Mathf.Min(PillWidthMm, _pillText.GetPreferredValues("not connected").x + ChipPadRatio * body);
        float pillLeft = editLeft - GapMm - pillW;
        HudUi.Place(_pill.rectTransform, pillLeft, top + (HeaderHeightMm - chipH) / 2f, pillW, chipH);

        float ipLeft = chipLeft + chipW + 2f * GapMm;
        _ip = HudUi.Label(root, "IP", "", title, TextAlignmentOptions.Left);
        _ip.textWrappingMode = TextWrappingModes.NoWrap;
        _ip.overflowMode = TextOverflowModes.Ellipsis;
        HudUi.Place(_ip.rectTransform, ipLeft, top, pillLeft - GapMm - ipLeft, HeaderHeightMm);
        BuildVlaPill(root, top + (HeaderHeightMm - chipH) / 2f, chipH, pillLeft - GapMm, pillLeft - GapMm - ipLeft);
        top += HeaderHeightMm + GapMm;

        var divider = HudUi.Box(root, "Divider", HudTheme.Divider);
        HudUi.Place(divider.rectTransform, PaddingMm, top, WidthMm - 2f * PaddingMm, DividerMm);
        return top + DividerMm + GapMm;
    }

    // Header buttons fit their label (text + 1.5 x body font each side in all).
    static float ButtonWidth(Button b, float body)
    {
        var t = b.GetComponentInChildren<TextMeshProUGUI>();
        return t.GetPreferredValues(t.text).x + 1.5f * body;
    }

    // Section titles and the vertical dividers between the sections.
    void BuildSections(RectTransform root, Cursor at, ImageSubscriber images)
    {
        float font = HudTheme.BodyFontBase * HudUi.MmPerMetre * SectionTitleRatio;
        var titles = new[] { ("CONTROL", at.ControlX), ("VIEW", at.ViewX), ("CAMERAS", at.CameraX),
                             (images.InSetup ? "SETUP" : "RECORD", at.RecordX) };
        foreach (var (text, x) in titles)
        {
            var t = HudUi.Label(root, "Section " + text, text, font, TextAlignmentOptions.Left);
            t.fontStyle = FontStyles.Bold;
            t.characterSpacing = 8f;
            t.color = HudTheme.Muted;
            t.textWrappingMode = TextWrappingModes.NoWrap;
            HudUi.Place(t.rectTransform, x, at.TitleTop, 600f, SectionTitleMm);
        }
        foreach (float x in new[] { at.ViewX, at.CameraX, at.RecordX })
        {
            var d = HudUi.Box(root, "Section Divider", HudTheme.Divider);
            HudUi.Place(d.rectTransform, x - SectionPadMm - DividerMm, at.TitleTop, DividerMm, at.Bottom - at.TitleTop);
        }
    }

    // CONTROL: Control robot, Lazy follow, and the Input switch (HudBar.Collect.cs).
    void BuildControls(RectTransform root, Cursor at, ImageSubscriber images, TeleopHud hud)
    {
        float body = HudTheme.BodyFontBase * HudUi.MmPerMetre;

        // Control robot: TF (head/controller poses) + Joy. Off = the robot receives nothing.
        // Turning it on starts a 2 s countdown (see ControlCountdown); off is immediate.
        var joy = HudUi.Toggle(root, "Control robot", body, _publisher.controlRobot, RequestControl);
        _countdown = new ControlCountdown(_publisher, joy);
        joy.interactable = !images.InSetup;  // setup mode stays in layout mode
        HudUi.Place((RectTransform)joy.transform, at.ControlX, at.Row(0), ControlSectionMm, RowHeightMm);
        var lazy = HudUi.Toggle(root, "Lazy follow", body, hud.LazyFollow, hud.SetLazyFollow);
        HudUi.Place((RectTransform)lazy.transform, at.ControlX, at.Row(1), ControlSectionMm, RowHeightMm);
        BuildInput(root, at.ControlX, at.Row(2), ControlSectionMm, body);
    }

    // VIEW: Blocks | First person; Robot model + its opacity; Hands + Recenter; Passthrough + the first-person hint.
    void BuildView(RectTransform root, Cursor at, ImageSubscriber images, TeleopHud hud)
    {
        float body = HudTheme.BodyFontBase * HudUi.MmPerMetre;
        bool hasModel = images.Profile.HasModel;

        // Camera layout: segmented Blocks | First person, for robots with a model.
        _blocksButton = HudUi.Button(root, "Blocks", body, () => hud.SetCameraLayout(FirstPersonView.LayoutBlocks));
        HudUi.Place((RectTransform)_blocksButton.transform, at.ViewX, at.Row(0), at.ViewHalf, RowHeightMm);
        _firstPersonButton = HudUi.Button(root, "First person", body, () => hud.SetCameraLayout(FirstPersonView.LayoutFirstPerson));
        HudUi.Place((RectTransform)_firstPersonButton.transform, at.ViewRight, at.Row(0), at.ViewHalf, RowHeightMm);

        // Robot model meshes on / off and their opacity: need the robot's 3D model; without one they are greyed out.
        _modelToggle = HudUi.Toggle(root, "Robot model", body, hud.RobotModelOn, on => hud.SetRobotModel(on));
        _modelToggle.interactable = hasModel && !images.InSetup;
        HudUi.Place((RectTransform)_modelToggle.transform, at.ViewX, at.Row(1), at.ViewHalf, RowHeightMm);
        _modelOpacityButton = HudUi.Button(root, ModelOpacity.Label(hud.ModelOpacity), body,
                                           () => hud.SetModelOpacity(ModelOpacity.Next(hud.ModelOpacity)));
        _modelOpacityButton.interactable = hasModel && hud.RobotModelOn;
        HudUi.Place((RectTransform)_modelOpacityButton.transform, at.ViewRight, at.Row(1), at.ViewHalf, RowHeightMm);

        _handsButton = HudUi.Button(root, HandModelFade.Label(hud.HandOpacity), body,
                                    () => hud.SetHandOpacity(HandModelFade.Next(hud.HandOpacity)));
        _handsButton.interactable = hasModel;
        HudUi.Place((RectTransform)_handsButton.transform, at.ViewX, at.Row(2), at.ViewHalf, RowHeightMm);
        if (hasModel)
        {
            _recenter = HudUi.Button(root, "Recenter", body, hud.Recenter);
            HudUi.Place((RectTransform)_recenter.transform, at.ViewRight, at.Row(2), at.ViewHalf, RowHeightMm);
        }

        var passthrough = HudUi.Toggle(root, "Passthrough", body, PassthroughMode.Enabled, on =>
        {
            PassthroughMode.Enabled = on;
            PassthroughMode.Apply(Camera.main, on);
        });
        HudUi.Place((RectTransform)passthrough.transform, at.ViewX, at.Row(3), at.ViewHalf, RowHeightMm);
        if (hasModel)
        {
            _fpHint = HudUi.Label(root, "First person hint", "Arms appear twice\n(image + model)", body * 0.7f,
                                  TextAlignmentOptions.Left);
            _fpHint.color = HudTheme.Muted;
            HudUi.Place(_fpHint.rectTransform, at.ViewRight, at.Row(3), at.ViewHalf, RowHeightMm);
        }
    }

    // The model or the layout changed (or a toggle press was refused): follow it. The layout buttons
    // need a robot model (without one: Blocks shown as selected, greyed); Recenter needs the model shown or
    // first person; the opacity needs the meshes shown; the hint is about the first-person layout.
    void SyncView()
    {
        if (_hud == null) return;
        bool hasModel = _images != null && _images.Profile.HasModel;
        bool model = _hud.RobotModelOn;
        string layout = hasModel ? _hud.CameraLayout : FirstPersonView.LayoutBlocks;
        if (_modelToggle != null) _modelToggle.SetIsOnWithoutNotify(model);
        Segment(_blocksButton, layout == FirstPersonView.LayoutBlocks, hasModel);
        Segment(_firstPersonButton, layout == FirstPersonView.LayoutFirstPerson, hasModel);
        if (_recenter != null) _recenter.gameObject.SetActive(model || _hud.FirstPerson);
        if (_modelOpacityButton != null)
        {
            _modelOpacityButton.interactable = model;
            _modelOpacityButton.GetComponentInChildren<TextMeshProUGUI>().text = ModelOpacity.Label(_hud.ModelOpacity);
        }
        if (_fpHint != null) _fpHint.gameObject.SetActive(_hud.FirstPerson);
        if (_handsButton != null)
        {
            _handsButton.interactable = _hud.FirstPerson;   // the hand models are only changed in first person
            _handsButton.GetComponentInChildren<TextMeshProUGUI>().text = HandModelFade.Label(_hud.HandOpacity);
        }
    }

    // Segmented control look: the selected button is tinted with the accent colour (25 %), text white.
    static void Segment(Button button, bool selected, bool interactable)
    {
        if (button == null) return;
        button.interactable = interactable;
        button.GetComponent<Image>().color = selected ? HudTheme.WithAlpha(HudTheme.Accent, SelectedSegmentAlpha) : HudTheme.Control;
        var text = button.GetComponentInChildren<TextMeshProUGUI>();
        if (text != null) text.color = Color.white;
    }

    // Reset layout shows every camera again, and cameras can be renamed; keep the toggles in step
    // without re-triggering them.
    void SyncCameraToggles()
    {
        foreach (var (panel, toggle) in _cameraToggles)
        {
            toggle.SetIsOnWithoutNotify(_images.IsOn(panel));
            var label = toggle.GetComponentInChildren<TextMeshProUGUI>();
            if (label != null) label.text = panel.Label;
        }
    }

    void OnDestroy()
    {
        if (_hud != null) _hud.ViewChanged -= SyncView;
        if (_images != null)
        {
            _images.VisibilityReset -= SyncCameraToggles;
            _images.LabelsChanged -= SyncCameraToggles;
        }
    }

    void Update()
    {
        _ip.text = _publisher.DisplayedIp;
        UpdateVlaPill();
        UpdateCollectButtons();

        if (_namespaceLabel != null)
        {
            if (_namespaceKeyboard.IsOpen)
                _namespaceLabel.text = "Joy: /" + QuestControllerPublisher.TypingDisplay(_namespaceKeyboard.Text, "") + "/" + RosNames.Joy;
            string ns = _namespaceKeyboard.Poll();
            if (ns != null) SetNamespace(ns);
            else if (!_namespaceKeyboard.IsOpen && _namespaceLabel.text.Contains("|"))
                _namespaceLabel.text = NamespaceButtonText(_images.Profile);   // cancelled
        }

        bool connected = !_publisher.HasConnectionError;
        if (_shownConnected != connected)
        {
            _shownConnected = connected;
            var c = connected ? HudTheme.Good : HudTheme.Bad;
            _pill.color = HudTheme.PillBackground(c);
            _pillText.color = c;
            _pillText.text = connected ? "connected" : "not connected";
        }

        bool joy = _publisher.controlRobot;
        if (_images.InSetup)
        {
            if (_shownJoy == null)
            {
                _shownJoy = false;
                _joyChip.color = HudTheme.PillBackground(HudTheme.Accent);
                _joyText.color = HudTheme.Accent;
                _joyText.text = SetupChipText(_images);
            }
        }
        else if (_shownJoy != joy)
        {
            _shownJoy = joy;
            var c = joy ? HudTheme.Warn : HudTheme.Accent;
            _joyChip.color = HudTheme.PillBackground(c);
            _joyText.color = c;
            _joyText.text = joy ? JoyOnText : JoyOffText;
            _outline.color = joy ? HudTheme.WithAlpha(c, JoyOutlineAlpha) : Color.clear;
        }
    }
}
