using TMPro;
using UnityEngine;
using UnityEngine.UI;

// The bar's data-collection buttons (RobotProfile.collectControls, see CollectControls): Input (controller / hand),
// Record (Pause / Resume while recording), Save and Discard, in the camera slots after the camera toggles. The record
// label follows the recorder status (VlaStatus), so it says what a press will do. The rest is in HudBar.cs.
public partial class HudBar
{
    const int CollectSlots = 4;

    CollectControls _collect;
    TextMeshProUGUI _inputLabel, _recordLabel;
    Button _saveButton, _discardButton;
    string _shownInput;
    VlaStatusRule.Look? _shownRecordLook;

    public CollectControls Collect => _collect;

    // Returns the next free camera slot.
    int BuildCollectButtons(RectTransform root, Cursor at, float body, int slot)
    {
        _collect = CollectControls.For(_publisher);
        var input = HudUi.Button(root, "", body, _collect.ToggleInput);
        _inputLabel = input.GetComponentInChildren<TextMeshProUGUI>();
        var record = HudUi.Button(root, "", body, _collect.Record);
        _recordLabel = record.GetComponentInChildren<TextMeshProUGUI>();
        _saveButton = HudUi.Button(root, "Save", body, _collect.Save);
        _discardButton = HudUi.Button(root, "Discard", body, _collect.Discard);
        foreach (var b in new[] { input, record, _saveButton, _discardButton })
        {
            at.CameraSlot(slot++, out float left, out float top);
            HudUi.Place((RectTransform)b.transform, left, top, at.CameraColW, RowHeightMm);
        }
        UpdateCollectButtons();
        return slot;
    }

    void UpdateCollectButtons()
    {
        if (_collect == null) return;
        if (_shownInput != _collect.Input)
        {
            _shownInput = _collect.Input;
            _inputLabel.text = _collect.HandInput ? "Input: Hand" : "Input: Controller";
        }
        var look = VlaStatus.Latest != null ? VlaStatus.Latest.Look : VlaStatusRule.Look.Hidden;
        if (_shownRecordLook == look) return;
        _shownRecordLook = look;
        _recordLabel.text = CollectControls.RecordLabel(look);
        _recordLabel.color = look == VlaStatusRule.Look.Recording ? HudTheme.Record : Color.white;
        // Save / Discard only mean something for an episode in progress.
        bool episode = look == VlaStatusRule.Look.Recording || look == VlaStatusRule.Look.Paused;
        _saveButton.interactable = _discardButton.interactable = episode;
    }
}
