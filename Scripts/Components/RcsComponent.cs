using UnityEngine;

namespace RocketSim
{
    // Attached to RCS parent GO inside the prefab.
    public class RcsComponent : MonoBehaviour
    {
        [Header("RCS Specs — written by RocketAssembly.ApplyPartsConfig")]
        [Range(100f, 5000f)] public float thrustPerThruster = 1800f;

        public void Reposition(float bodyRadius = 1.83f)
        {
            for (int i = 0; i < transform.childCount; i++)
            {
                Transform rcs = transform.GetChild(i);
                var rcsPosition = bodyRadius * 0.93f;
                switch (rcs.name)
                {
                    case "RCS0": rcs.localPosition = new Vector3(rcsPosition, 0f, 0f); break;
                    case "RCS1": rcs.localPosition = new Vector3(-rcsPosition, 0f, 0f); break;
                    case "RCS2": rcs.localPosition = new Vector3(0f, 0f, rcsPosition); break;
                    case "RCS3": rcs.localPosition = new Vector3(0f, 0f, -rcsPosition); break;
                }
            }
        }
    }
}