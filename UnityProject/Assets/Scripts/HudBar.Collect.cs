using TMPro;
using UnityEngine;
using UnityEngine.UI;

// The bar's Input switch (CONTROL, shown while a hand_retarget node publishes its status) and the RECORD section:
// Record (Pause / Resume while recording), Save and Discard while a recorder publishes its status, else a note; in
// setup mode Save robot / Cancel. Commands go through CollectControls (sobits_teleop quest_record_bridge). The record
// label follows the recorder status (VlaStatus), so it says what a press will do. The rest is in HudBar.cs.
public partial class HudBar
{
    const string NoRecorderText = "No recorder running";

    CollectControls _collect;
    Button _inputButton, _recordButton, _saveButton, _discardButton;
    TextMeshProUGUI _inputLabel, _recordLabel, _recordNote;
    string _shownInput;
    bool? _shownInputButton, _shownRecorder;
    VlaStatusRule.Look? _shownRecordLook;

    public CollectControls Collect => _collect;
    public bool InputShown => _inputButton != null && _inputButton.gameObject.activeSelf;
    public bool RecordShown => _recordButton != null && _recordButton.gameObject.activeSelf;

    void BuildInput(RectTransform root, float left, float top, float width, float body)
    {
        _collect = CollectControls.For(_publisher);
        _inputButton = HudUi.Button(root, "", body, _collect.ToggleInput);
        _inputLabel = _inputButton.GetComponentInChildren<TextMeshProUGUI>();
        HudUi.Place((RectTransform)_inputButton.transform, left, top, width, RowHeightMm);
        _inputButton.gameObject.SetActive(false);
    }

    void BuildRecord(RectTransform root, Cursor at, ImageSubscriber images, TeleopHud hud)
    {
        float body = HudTheme.BodyFontBase * HudUi.MmPerMetre;
        if (images.InSetup)
        {
            var save = HudUi.Button(root, "Save robot", body, hud.SaveSetup);
            save.GetComponent<Image>().color = HudTheme.WithAlpha(HudTheme.Accent * SaveTint, 1f);
            HudUi.Place((RectTransform)save.transform, at.RecordX, at.Row(0), RecordSectionMm, RowHeightMm);
            var cancel = HudUi.Button(root, "Cancel", body, hud.CancelSetup);
            HudUi.Place((RectTransform)cancel.transform, at.RecordX, at.Row(1), RecordSectionMm, RowHeightMm);
            return;
        }
        _recordButton = HudUi.Button(root, "", body, _collect.Record);
        _recordLabel = _recordButton.GetComponentInChildren<TextMeshProUGUI>();
        _saveButton = HudUi.Button(root, "Save", body, _collect.Save);
        _discardButton = HudUi.Button(root, "Discard", body, _collect.Discard);
        int row = 0;
        foreach (var b in new[] { _recordButton, _saveButton, _discardButton })
            HudUi.Place((RectTransform)b.transform, at.RecordX, at.Row(row++), RecordSectionMm, RowHeightMm);
        _recordNote = HudUi.Label(root, "Record note", NoRecorderText, body * 0.85f, TextAlignmentOptions.TopLeft);
        _recordNote.color = HudTheme.Muted;
        HudUi.Place(_recordNote.rectTransform, at.RecordX, at.Row(0), RecordSectionMm, 2f * RowHeightMm + GapMm);
        UpdateCollectButtons();
    }

    // A recorder (collection stage) publishes; a deploy node's status is the policy's, not a recording.
    static bool RecorderRunning(VlaStatus rs) => rs != null && rs.Available && !rs.IsDeploy;

    void UpdateCollectButtons()
    {
        if (_collect == null) return;
        var hands = _hud != null ? _hud.HandStatus : null;
        bool retargeting = hands != null && hands.AnyAvailable;
        if (retargeting)
        {
            var d = hands.Latest(hands.Available(1) ? 1 : 0);
            _collect.NodeInput = d?.input;
        }
        if (_shownInputButton != retargeting)
        {
            _shownInputButton = retargeting;
            _inputButton.gameObject.SetActive(retargeting);
        }
        if (_shownInput != _collect.Input)
        {
            _shownInput = _collect.Input;
            _inputLabel.text = _collect.HandInput ? "Input: Hand" : "Input: Controller";
        }

        if (_recordButton == null) return;
        var rs = VlaStatus.Latest;
        bool recorder = RecorderRunning(rs);
        if (_shownRecorder != recorder)
        {
            _shownRecorder = recorder;
            foreach (var b in new[] { _recordButton, _saveButton, _discardButton }) b.gameObject.SetActive(recorder);
            _recordNote.gameObject.SetActive(!recorder);
        }
        var look = rs != null ? rs.Look : VlaStatusRule.Look.Hidden;
        if (_shownRecordLook == look) return;
        _shownRecordLook = look;
        _recordLabel.text = CollectControls.RecordLabel(look);
        _recordLabel.color = look == VlaStatusRule.Look.Recording ? HudTheme.Record : Color.white;
        // Save / Discard only mean something for an episode in progress.
        bool episode = look == VlaStatusRule.Look.Recording || look == VlaStatusRule.Look.Paused;
        _saveButton.interactable = _discardButton.interactable = episode;
    }
}
