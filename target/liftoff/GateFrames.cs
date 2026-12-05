using System;
using UnityEngine;

internal sealed class GateFrames : IDisposable
{
    private readonly AssetBundle bundle;
    private readonly GameObject frame;

    internal GateFrames(string path)
    {
        if (string.IsNullOrEmpty(path)) return;
        bundle = AssetBundle.LoadFromFile(path);
        if (bundle == null || (frame = bundle.LoadAsset<GameObject>("AigpGate")) == null)
            throw new ArgumentException("Expected an asset bundle containing AigpGate", nameof(path));
    }

    internal int Replace(RaceCheckpoint[] gates, Vector3 previous)
    {
        if (frame == null) return 0;
        var replaced = 0;
        foreach (var gate in gates)
        {
            var center = gate.VisualizerPosition;
            var arch = gate.transform.parent;
            if (arch != null && arch.name.StartsWith("GateFabricArch", StringComparison.Ordinal))
            {
                foreach (var renderer in arch.GetComponentsInChildren<Renderer>(true)) renderer.enabled = false;
                foreach (var collider in arch.GetComponentsInChildren<Collider>(true))
                    if (!collider.isTrigger) collider.enabled = false;
                foreach (var collider in gate.GetComponents<Collider>())
                {
                    if (!collider.isTrigger) continue;
                    collider.enabled = false;
                    UnityEngine.Object.Destroy(collider);
                }
                var opening = gate.gameObject.AddComponent<BoxCollider>();
                var scale = gate.transform.lossyScale;
                opening.isTrigger = true;
                opening.center = gate.transform.InverseTransformPoint(center);
                opening.size = new Vector3(1.5f / Mathf.Abs(scale.x), 1.5f / Mathf.Abs(scale.y), .6f / Mathf.Abs(scale.z));
                var rotation = gate.transform.rotation;
                if (Vector3.Dot(gate.transform.forward, previous - center) < 0f)
                    rotation *= Quaternion.Euler(0f, 180f, 0f);
                UnityEngine.Object.Instantiate(frame, center, rotation);
                replaced++;
            }
            previous = center;
        }
        return replaced;
    }

    public void Dispose()
    {
        if (bundle != null) bundle.Unload(false);
    }
}
