using System;
using TMPro;
using UnityEngine;
using UnityEngine.UI;

// The strip's HAND group (hand_retarget status, see HandRetargetStatus / HandStatusRule), after VLA, before BODY.
// One column per side whose retarget node publishes, left first:
//   dot (Good tracked / Warn holding / muted no hand yet) | bold "L tracking" / "L HOLD" / "L no hand" over a muted
//   "3finger · dex" (mode · backend; one-mode hands show the hand, "yubi · rules")
// Columns have a fixed width from their widest text, so the group keeps its width while the state changes; it changes
// only when a side appears or goes silent. Built the first time a retarget node is heard and shown only while one is.
// Its divider is named "Hand Divider" (not "Group Divider"), like the VLA group's.
public partial class StatusStrip
{
    const string HandDetailSample = "2finger · rules";

    Func<HandRetargetStatus> _hands;
    RectTransform _handGroup;
    readonly RectTransform[] _handCol = new RectTransform[2];
    readonly Image[] _handDot = new Image[2];
    readonly TextMeshProUGUI[] _handLabel = new TextMeshProUGUI[2], _handDetail = new TextMeshProUGUI[2];
    float _handWidth, _handStart, _handColW;
    readonly bool[] _handSideShown = new bool[2];

    public bool HandShown => _handGroup != null && _handGroup.gameObject.activeSelf;
    // Width the HAND group adds to the strip while shown (mm, divider included).
    public float HandWidthMm => _handWidth;

    void BuildHand()
    {
        _handGroup = Group(_root, "Hand Group");
        _handStart = Divider(_handGroup, 0f, "Hand Divider");
        float small = _font * VlaTaskRatio;
        float lineH = _font * LineRatio, smallH = small * LineRatio;
        float top = (HeightMm - lineH - smallH) / 2f;
        for (int k = 0; k < 2; k++)
        {
            var col = _handCol[k] = Group(_handGroup, k == 0 ? "Hand Left" : "Hand Right");
            _handDot[k] = HudUi.Round(HudUi.Box(col, "Hand Dot", HudTheme.Muted), DotMm / 2f);
            HudUi.Place(_handDot[k].rectTransform, 0f, top + (lineH - DotMm) / 2f, DotMm, DotMm);
            _handLabel[k] = Line(col, "Hand Label", _font);
            _handLabel[k].fontStyle = FontStyles.Bold;
            _handDetail[k] = Line(col, "Hand Detail", small);
            _handDetail[k].overflowMode = TextOverflowModes.Ellipsis;
            _handDetail[k].color = HudTheme.Muted;
        }
        // As wide as the widest label ("R no hand" / "R tracking") or a typical detail line.
        float textW = 0f;
        foreach (var state in new[] { HandStatusRule.Tracked, HandStatusRule.Lost, HandStatusRule.Waiting })
            textW = Mathf.Max(textW, _handLabel[1].GetPreferredValues(HandStatusRule.Label(1, state)).x);
        textW = Mathf.Ceil(Mathf.Max(textW, _handDetail[1].GetPreferredValues(HandDetailSample).x)) + 4f;
        for (int k = 0; k < 2; k++)
        {
            HudUi.Place(_handLabel[k].rectTransform, DotMm + GapMm, top, textW, lineH);
            HudUi.Place(_handDetail[k].rectTransform, DotMm + GapMm, top + lineH, textW, smallH);
        }
        _handColW = DotMm + GapMm + textW;
        _handGroup.gameObject.SetActive(false);
    }

    // Columns of the sides shown, left to right; the group's width follows (Layout moves BODY).
    void PlaceHandColumns()
    {
        float x = _handStart;
        bool first = true;
        for (int k = 0; k < 2; k++)
        {
            _handCol[k].gameObject.SetActive(_handSideShown[k]);
            if (!_handSideShown[k]) continue;
            if (!first) x += GroupGapMm;
            HudUi.Place(_handCol[k], x, 0f, _handColW, HeightMm);
            x += _handColW;
            first = false;
        }
        _handWidth = x;
    }

    // Every frame: show / hide the group and its columns with the feed (the strip resizes).
    void UpdateHand()
    {
        var hs = _hands?.Invoke();
        bool show = hs != null && hs.AnyAvailable;
        if (show && _handGroup == null) BuildHand();
        if (_handGroup == null) return;
        bool relayout = show != _handGroup.gameObject.activeSelf;
        if (show)
            for (int k = 0; k < 2; k++)
            {
                bool side = hs.Available(k);
                if (side != _handSideShown[k]) { _handSideShown[k] = side; relayout = true; }
            }
        if (!relayout) return;
        if (show) PlaceHandColumns();
        _handGroup.gameObject.SetActive(show);
        Layout();
        if (show) UpdateHandTexts();
    }

    // At the strip's text rate (and when the group appears).
    void UpdateHandTexts()
    {
        if (!HandShown) return;
        var hs = _hands?.Invoke();
        if (hs == null) return;
        for (int k = 0; k < 2; k++)
        {
            if (!_handSideShown[k]) continue;
            var d = hs.Latest(k);
            string state = d?.state ?? HandStatusRule.Waiting;
            _handDot[k].color = HandStatusRule.Dot(state);
            _handLabel[k].text = HandStatusRule.Label(k, state);
            _handLabel[k].color = HandStatusRule.Text(state);
            _handDetail[k].text = HandStatusRule.Detail(d);
        }
    }
}
