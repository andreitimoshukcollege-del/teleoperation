using TMPro;
using UnityEngine;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR
{
    /// <summary>What is said about the simulated copy beside the robot (docs/adr/0041 section 8) is longer than SIMULATION's pill holds.</summary>
    public sealed partial class ReconScenePanel
    {
        private bool _worldLabelWide;
        private float _narrowBacking, _narrowFontMax;
        private Vector2 _narrowText;
        private TextWrappingModes _narrowWrapping;

        /// <summary>SIMULATION's pill as wide as the last look's, its words on up to two lines; and back.</summary>
        private void FitWorldLabel(bool wide)
        {
            if (wide == _worldLabelWide || _worldLabelText == null) return;
            _worldLabelWide = wide;
            Transform backing = _worldLabel.transform.Find("Backing");
            RectTransform text = _worldLabelText.rectTransform;
            if (wide)
            {
                _narrowBacking = backing != null ? backing.localScale.x : 0f;
                (_narrowText, _narrowFontMax, _narrowWrapping) = (text.sizeDelta, _worldLabelText.fontSizeMax, _worldLabelText.textWrappingMode);
            }

            if (backing != null) backing.localScale = new Vector3(wide ? LastLookWidth : _narrowBacking, backing.localScale.y, backing.localScale.z);
            text.sizeDelta = wide ? new Vector2(LastLookWidth - LastLookTextMargin, _narrowText.y) : _narrowText;
            _worldLabelText.fontSizeMax = wide ? LastLookFontMax : _narrowFontMax;
            _worldLabelText.textWrappingMode = wide ? TextWrappingModes.Normal : _narrowWrapping;
        }
    }
}
