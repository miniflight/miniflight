using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using Json = Newtonsoft.Json.JsonConvert;
using TMPro;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.UI;

internal sealed class Samples : IDisposable
{
    private readonly StreamWriter poses;
    private readonly GateFrames frames;
    private readonly Queue<string> menu;
    private object drone;
    private Rigidbody body;
    private float nextMenu, nextPose;

    internal Samples(string path, string asset, string steps)
    {
        poses = new StreamWriter(new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.ReadWrite)) { AutoFlush = true };
        frames = new GateFrames(asset);
        menu = new Queue<string>((steps ?? "").Split(new[]{'|'}, StringSplitOptions.RemoveEmptyEntries));
    }

    private static float[] Vector(Vector3 v) => new[] {v.x, v.y, v.z};

    internal void Tick()
    {
        var now = Time.realtimeSinceStartup;
        var scene = SceneManager.GetActiveScene().name;
        if (scene == "MainMenu" || scene == "LevelSelectMenu") { AdvanceMenu(now); return; }
        if (now < nextPose) return;
        nextPose = now + .02f;
        var manager = FlightManager.use;
        var current = manager != null ? manager.CurrentDrone : null;
        if (!ReferenceEquals(current, drone))
        {
            drone = current;
            var property = current?.GetType().GetProperties(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance)
                .FirstOrDefault(p => p.PropertyType == typeof(Rigidbody) && p.GetIndexParameters().Length == 0);
            body = property?.GetValue(current) as Rigidbody;
        }
        if (body == null) return;
        var t = body.transform;
        poses.WriteLine(Json.SerializeObject(new {
            kind = "pose", time = Time.time, position = Vector(body.position), velocity = Vector(body.velocity),
            angular = Vector(body.angularVelocity), forward = Vector(t.forward), right = Vector(t.right), up = Vector(t.up)
        }));
    }

    internal string Course(RaceCheckpoint[] gates)
    {
        if (body == null) return null;
        var count = frames.Replace(gates, body.position);
        return Json.SerializeObject(new {
            gate_centers = gates.Select(g => g.VisualizerPosition).Select(p => new[] {p.z,p.x,-p.y}),
            gates = gates.Select(g => new { id = g.CheckpointID, center = Vector(g.VisualizerPosition),
                  normal = Vector(g.transform.forward), right = Vector(g.transform.right) }),
            aigp_frames = count
        });
    }

    private static string Label(Button button) => string.Join(" ", button.GetComponentsInChildren<Text>()
        .Select(t => t.text).Concat(button.GetComponentsInChildren<TMP_Text>().Select(t => t.text))).Trim();

    private void AdvanceMenu(float now)
    {
        if (menu.Count == 0 || now < nextMenu) return;
        nextMenu = now + 1f;
        var buttons = UnityEngine.Object.FindObjectsOfType<Button>().Where(b => b.interactable).ToArray();
        var notice = buttons.FirstOrDefault(b => Label(b) == "CONFIRM" &&
            (b.transform.parent?.parent?.GetComponentsInChildren<Text>()
                .Any(t => t.text.Contains("External modifications to the game")) ?? false));
        if (notice != null) { notice.onClick.Invoke(); return; }
        var step = menu.Peek();
        var options = buttons.Select(b => (button: b, label: Label(b))).ToArray();
        var match = options.FirstOrDefault(option => option.label == step);
        if (match.button == null)
            match = options.FirstOrDefault(option => option.label.EndsWith(" " + step, StringComparison.Ordinal));
        if (match.button == null) return;
        menu.Dequeue();
        Debug.Log($"Miniflight selected {step}");
        match.button.onClick.Invoke();
    }


    public void Dispose() { poses.Dispose(); frames.Dispose(); }
}
