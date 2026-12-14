using TMPro;
using UnityEngine;
using UnityEngine.UI;

// The bar's CAMERAS section (camera toggles, Compressed, Reset layout, and for added robots Find cameras / Joy
// namespace) with their helpers; the rest is in HudBar.cs.
public partial class HudBar
{
    // CAMERAS: one toggle per camera, Compressed images, Reset layout, then (added robots) Find cameras and the Joy
    // namespace; two per row.
    void BuildCameraToggles(RectTransform root, Cursor at, ImageSubscriber images)
    {
        float body = HudTheme.BodyFontBase * HudUi.MmPerMetre;
        int slot = 0;
        void Put(Component c)
        {
            at.CameraSlot(slot++, out float left, out float top);
            HudUi.Place((RectTransform)c.transform, left, top, at.CameraColW, RowHeightMm);
        }
        foreach (var cam in images.Panels)
        {
            var t = HudUi.Toggle(root, cam.Label, body, images.IsOn(cam), on => images.SetCameraVisible(cam, on));
            _cameraToggles.Add((cam, t));
            Put(t);
        }

        // Compressed images (global, default on). Off = raw image topics. Topics cannot be unsubscribed,
        // so a change reopens the robot screen through the selection screen (RobotSelectionHud.AutoOpen).
        var compressed = HudUi.Toggle(root, "Compressed", body, ImageSubscriber.Compressed, on =>
        {
            if (on == ImageSubscriber.Compressed) return;
            Settings.Compressed = on;
            Settings.Save();
            RobotSelectionHud.AutoOpen = images.Profile;
            _publisher.BackToRobotSelection();
        });
        compressed.interactable = !images.InSetup;   // reopening would drop the robot being set up
        Put(compressed);
        Put(HudUi.Button(root, "Reset layout", body, images.ResetLayout));

        if (images.Profile.isCustom)
        {
            Put(BuildFindCameras(root, body, images));
            Put(BuildNamespaceButton(root, body, images));
        }
    }

    Button BuildFindCameras(RectTransform root, float body, ImageSubscriber images)
    {
        var find = HudUi.Button(root, FindCamerasText, body, null);
        var findLabel = find.GetComponentInChildren<TextMeshProUGUI>();
        find.onClick.AddListener(() =>
        {
            if (findLabel.text != FindCamerasText) return;   // a search is already running
            findLabel.text = "Searching\u2026";
            images.FindNewCameras(added =>
            {
                // When cameras were added the bar is rebuilt (TeleopHud); otherwise say so briefly.
                if (this == null || added > 0) return;
                findLabel.text = "No new cameras";
                StartCoroutine(ResetLabelLater(findLabel));
            });
        });
        return find;
    }

    // Joy namespace: typed on the Quest keyboard; confirming it empty means no namespace.
    Button BuildNamespaceButton(RectTransform root, float body, ImageSubscriber images)
    {
        var ns = HudUi.Button(root, NamespaceButtonText(images.Profile), body, null);
        _namespaceLabel = ns.GetComponentInChildren<TextMeshProUGUI>();
        ns.onClick.AddListener(() => _namespaceKeyboard.Open(images.Profile.robotNamespace, allowEmpty: true));
        return ns;
    }

    const string FindCamerasText = "Find cameras";

    readonly TextKeyboard _namespaceKeyboard = new TextKeyboard();
    TextMeshProUGUI _namespaceLabel;

    static string NamespaceButtonText(RobotProfile robot)
        => string.IsNullOrEmpty(robot.robotNamespace) ? $"Joy: /{RosNames.Joy}" : $"Joy: /{robot.robotNamespace}/{RosNames.Joy}";

    System.Collections.IEnumerator ResetLabelLater(TextMeshProUGUI label)
    {
        yield return new WaitForSeconds(3f);
        if (label != null) label.text = FindCamerasText;
    }

    // Change the added robot's Joy namespace ("" = none) and keep it.
    void SetNamespace(string ns)
    {
        var robot = _images.Profile;
        _publisher.SetNamespace(ns);
        robot.robotNamespace = _publisher.robotNamespace;
        if (!_images.InSetup) RobotLibrary.Save(robot);
        _namespaceLabel.text = NamespaceButtonText(robot);
        if (_images.InSetup) _joyText.text = SetupChipText(_images);
    }

    static string SetupChipText(ImageSubscriber images)
    {
        string ns = images.Profile.robotNamespace;
        return string.IsNullOrEmpty(ns) ? "SETUP · no namespace" : $"SETUP · /{ns}";
    }
}
