using Teleop.Bridge;
using TMPro;
using UnityEngine;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR
{
    /// <summary>The word over the outline of a thing that may be new (docs/adr/0041 section 11), written as "taken up" is.</summary>
    public sealed partial class ReconScenePanel
    {
        private readonly Transform[] _maybeNew = new Transform[ScanWorldTwin.MostMaybeNewNamed];

        private void MakeMaybeNewLabels()
        {
            for (int i = 0; i < _maybeNew.Length; i++)
            {
                _maybeNew[i] = Instantiate(toast.gameObject, toast.parent).transform;
                _maybeNew[i].name = "MaybeNewLabel";
                _maybeNew[i].localScale = toast.localScale * TakenUpScale;
                TMP_Text word = _maybeNew[i].GetComponentInChildren<TMP_Text>(true);
                if (word != null)
                {
                    word.text = ScanWorldTwin.MaybeNewWord;
                    word.color = new Color(0.35f, 0.9f, 1f); // not the amber of "taken up"
                }

                _maybeNew[i].gameObject.SetActive(false);
            }
        }

        private void UpdateMaybeNew(Vector3 eye)
        {
            for (int i = 0; i < _maybeNew.Length; i++)
            {
                if (_maybeNew[i] == null) continue;
                bool on = _world != null && i < _world.MaybeNewCount;
                if (_maybeNew[i].gameObject.activeSelf != on) _maybeNew[i].gameObject.SetActive(on);
                if (!on) continue;
                Vector3 at = _world.MaybeNewAt(i) + new Vector3(0f, TakenUpAbove, 0f);
                _maybeNew[i].SetPositionAndRotation(at, Quaternion.LookRotation(at - eye, Vector3.up));
            }
        }
    }
}
