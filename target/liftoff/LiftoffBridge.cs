/*
MIT License

Copyright (c) 2026 Nicholas Leland

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Reflection;
using System.Text;
using System.Threading;
using BepInEx;
using BepInEx.Logging;
using HarmonyLib;
using Rewired;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.UI;

namespace MiniflightBridge
{
    [BepInPlugin("com.miniflight.liftoff.bridge", "Miniflight Liftoff Bridge", "0.1.0")]
    public class Plugin : BaseUnityPlugin
    {
        internal static ManualLogSource Log;
        internal static Plugin Instance;

        // Wire protocol: magic(1) + seq(2) + cmd(1) + roll(4) + pitch(4) + yaw(4) + throttle(4) + flags(1) = 21 bytes
        private const byte Magic = 0x4D; // 'M'
        private const int PacketSize = 21;
        private const byte CmdSticks = 1;
        private const byte CmdArm = 2;
        private const byte CmdDisarm = 3;
        private const byte FlagArmed = 1 << 0;

        // Environment configuration
        private int _controlPort;
        private bool _muteAudio;
        private bool _bridgeActive;
        private static BridgeRunner _runner;
        private bool _shutdownDone;

        // Direct UDP input state (lock-protected)
        internal static readonly object InputLock = new object();
        internal static bool InputOverrideActive;
        internal static float InjectedRoll;
        internal static float InjectedPitch;
        internal static float InjectedYaw;
        internal static float InjectedThrottle = -1.0f;
        internal static bool InjectedArmed;
        internal static bool ArmEdgePending;
        internal static bool DisarmEdgePending;
        internal static long LastCommandTicks;
        private const double FailsafeSeconds = 0.5;

        // Rewired action IDs resolved dynamically at runtime
        internal static int ActionThrottle = -1;
        internal static int ActionYaw = -1;
        internal static int ActionPitch = -1;
        internal static int ActionRoll = -1;
        internal static int ActionArm = -1;
        internal static int ActionDisarm = -1;
        private static bool _actionsLogged;

        // Main-thread command queue
        private UdpClient _udp;
        private Thread _udpThread;
        private volatile bool _running;

        // Race observer state
        private StreamWriter _statusWriter;
        private bool _gateCentersPublished;
        private bool _raceStarted;
        private bool _raceCompleted;
        private bool _raceValid = true;
        private float _raceStartUnityTime;
        private float _raceFinishTimeSeconds;
        private int _activeGateIndex;
        private int _currentLap = 1;
        private int _totalLaps = 1;
        private int _collisionCount;
        private bool _droneArmed;
        private float _nextStatusWriteTime;
        private List<string> _orderedCheckpointIds = new List<string>();
        private FlightManager _hookedFlightManager;
        private CurrentContentContainer _hookedContentContainer;
        private Harmony _harmony;
        private Samples samples;

        private void Awake()
        {
            Instance = this;
            Log = Logger;

            var pose = System.Environment.GetEnvironmentVariable("MINIFLIGHT_LIFTOFF_POSE_FILE");
            var status = System.Environment.GetEnvironmentVariable("MINIFLIGHT_RACE_STATUS_FILE");
            if (!int.TryParse(System.Environment.GetEnvironmentVariable("MINIFLIGHT_CONTROL_PORT"), out _controlPort)
                || _controlPort <= 0 || string.IsNullOrEmpty(pose) || string.IsNullOrEmpty(status)) return;
            _bridgeActive = true;
            _muteAudio = Application.isBatchMode;
            Application.runInBackground = true;
            if (_muteAudio)
            {
                AudioListener.volume = 0f;
            }
            _statusWriter = new StreamWriter(new FileStream(status, FileMode.Create, FileAccess.Write, FileShare.ReadWrite),
                new UTF8Encoding(false)) { AutoFlush = true };

            _harmony = new Harmony("com.miniflight.liftoff.bridge");
            ApplyHarmonyPatches();

            InputOverrideActive = true;
            StartUdpServer(_controlPort);

            // Survive BepInEx_Manager destruction when HideManagerGameObject = false:
            // host our Update loop on a HideAndDontSave runner and re-ensure it on every scene load.
            SceneManager.sceneLoaded += OnSceneLoaded;
            Application.quitting += Shutdown;
            EnsureRunner();
            samples = new Samples(pose, System.Environment.GetEnvironmentVariable("MINIFLIGHT_LIFTOFF_GATE_BUNDLE"),
                System.Environment.GetEnvironmentVariable("MINIFLIGHT_LIFTOFF_MENU"));

        }

        private static void OnSceneLoaded(Scene scene, LoadSceneMode mode)
        {
            Log?.LogInfo($"Scene loaded: '{scene.name}' (mode={mode})");
            if (Instance != null && Instance._muteAudio) AudioListener.volume = 0f;
            EnsureRunner();
        }

        internal static void EnsureRunner()
        {
            if (_runner != null) return;
            var go = new GameObject("MiniflightBridgeRunner");
            go.hideFlags = HideFlags.HideAndDontSave;
            DontDestroyOnLoad(go);
            _runner = go.AddComponent<BridgeRunner>();
            Log?.LogInfo("Created persistent MiniflightBridgeRunner.");
        }

        private void Shutdown()
        {
            if (_shutdownDone) return;
            _shutdownDone = true;
            _running = false;
            SceneManager.sceneLoaded -= OnSceneLoaded;
            try { _udp?.Close(); } catch { }
            try { _statusWriter?.Dispose(); } catch { }
            samples?.Dispose();
            try { _harmony?.UnpatchSelf(); } catch { }
        }

        internal void Tick()
        {
            if (!_bridgeActive) return;

            if (_muteAudio && AudioListener.volume != 0f)
            {
                AudioListener.volume = 0f;
            }

            ResolveRewiredActions();
            EnsureFlightHooks();
            samples?.Tick();

            // Failsafe sticks if control packets stop arriving.
            if (InputOverrideActive)
            {
                lock (InputLock)
                {
                    if (LastCommandTicks > 0)
                    {
                        double age = (Stopwatch.GetTimestamp() - LastCommandTicks) / (double)Stopwatch.Frequency;
                        if (age > FailsafeSeconds)
                        {
                            InjectedRoll = 0f;
                            InjectedPitch = 0f;
                            InjectedYaw = 0f;
                            InjectedThrottle = -1f;
                        }
                    }
                }
            }

            // Observe race state every 50ms (matching AIGP race.lua).
            if (_statusWriter != null && Time.realtimeSinceStartup >= _nextStatusWriteTime)
            {
                _nextStatusWriteTime = Time.realtimeSinceStartup + 0.05f;
                ObserveAndWriteRaceStatus();
            }
        }

        // ==================== Harmony Patches ====================

        private void ApplyHarmonyPatches()
        {
            try
            {
                // 1. Rewired input injection (completely unobfuscated in Rewired_Core.dll).
                if (_controlPort > 0)
                {
                    var pType = typeof(Player);
                    PatchPostfix(pType.GetMethod("GetAxis", new[] { typeof(int) }), nameof(RewiredPatches.GetAxisByIdPostfix));
                    PatchPostfix(pType.GetMethod("GetAxis", new[] { typeof(string) }), nameof(RewiredPatches.GetAxisByNamePostfix));
                    PatchPostfix(pType.GetMethod("GetAxisRaw", new[] { typeof(int) }), nameof(RewiredPatches.GetAxisByIdPostfix));
                    PatchPostfix(pType.GetMethod("GetAxisRaw", new[] { typeof(string) }), nameof(RewiredPatches.GetAxisByNamePostfix));
                    PatchPostfix(pType.GetMethod("GetButton", new[] { typeof(int) }), nameof(RewiredPatches.GetButtonByIdPostfix));
                    PatchPostfix(pType.GetMethod("GetButton", new[] { typeof(string) }), nameof(RewiredPatches.GetButtonByNamePostfix));
                    PatchPostfix(pType.GetMethod("GetButtonDown", new[] { typeof(int) }), nameof(RewiredPatches.GetButtonDownByIdPostfix));
                    PatchPostfix(pType.GetMethod("GetButtonDown", new[] { typeof(string) }), nameof(RewiredPatches.GetButtonDownByNamePostfix));
                }

                // 2. Race lifecycle hooks (all unobfuscated in Assembly-CSharp.dll).
                PatchPostfix(typeof(RaceCountdown).GetMethod("DoCountdown", Type.EmptyTypes), nameof(RacePatches.CountdownStartPostfix));
                PatchPostfix(typeof(RaceCountdown).GetMethod("DoCountdown", new[] { typeof(float) }), nameof(RacePatches.CountdownStartPostfix));
                PatchPostfix(typeof(RaceCheckpoint).GetMethod("Trigger", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance), nameof(RacePatches.CheckpointTriggerPostfix));
                PatchPostfix(typeof(RaceCheckpoint).GetMethod("MarkAsNext", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance), nameof(RacePatches.CheckpointMarkNextPostfix));
                PatchPostfix(typeof(DroneHUDModule.LapCounterDefault).GetMethod("DisplayLap", new[] { typeof(int), typeof(int) }), nameof(RacePatches.DisplayLapPostfix));
                PatchPostfix(typeof(SinglePlayerRaceScoreButtonPanel).GetMethod("OnEnable", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance), nameof(RacePatches.RaceFinishedPanelPostfix));
                PatchPostfix(typeof(DroneObjectCollider).GetMethod("HitWithPropeller", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance), nameof(RacePatches.PropHitPostfix));
                PatchPostfix(typeof(DroneTerrainCollider).GetMethod("HitWithPropeller", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance), nameof(RacePatches.PropHitPostfix));

                Log.LogInfo("Harmony patches applied.");
            }
            catch (Exception ex)
            {
                Log.LogError($"Harmony patch setup failed: {ex}");
            }
        }

        private void PatchPostfix(MethodInfo target, string patchMethodName)
        {
            if (target == null)
            {
                Log.LogWarning($"Patch target missing for {patchMethodName}");
                return;
            }
            var patchType = patchMethodName.StartsWith("Get") ? typeof(RewiredPatches) : typeof(RacePatches);
            var postfix = patchType.GetMethod(patchMethodName, BindingFlags.Static | BindingFlags.NonPublic | BindingFlags.Public);
            _harmony.Patch(target, postfix: new HarmonyMethod(postfix));
        }

        private void ResolveRewiredActions()
        {
            if (_actionsLogged || !ReInput.isReady || ReInput.mapping == null) return;
            _actionsLogged = true;
            foreach (var action in ReInput.mapping.Actions)
            {
                var lower = (action.name ?? "").ToLowerInvariant();
                if (ActionThrottle < 0 && lower.Contains("throttle")) ActionThrottle = action.id;
                else if (ActionYaw < 0 && lower.Contains("yaw")) ActionYaw = action.id;
                else if (ActionPitch < 0 && lower.Contains("pitch")) ActionPitch = action.id;
                else if (ActionRoll < 0 && lower.Contains("roll")) ActionRoll = action.id;
                else if (ActionArm < 0 && lower == "arm") ActionArm = action.id;
                else if (ActionDisarm < 0 && lower == "disarm") ActionDisarm = action.id;
            }
            Log.LogInfo($"Mapped Rewired IDs: throttle={ActionThrottle} yaw={ActionYaw} pitch={ActionPitch} roll={ActionRoll} arm={ActionArm} disarm={ActionDisarm}");
        }

        // ==================== FlightManager & Collision Hooks ====================

        private void EnsureFlightHooks()
        {
            var fm = FlightManager.use;
            var cc = CurrentContentContainer.use;
            if (fm == null || cc == null) return;
            if (fm == _hookedFlightManager && cc == _hookedContentContainer) return;

            _hookedFlightManager = fm;
            _hookedContentContainer = cc;
            Log.LogInfo($"Attaching FlightManager & CurrentContentContainer hooks (inRace={cc.InRace}, inInfinite={cc.InInfiniteRace}).");
            fm.onDroneResetStart += () =>
            {
                _raceStarted = false;
                _raceCompleted = false;
                _raceValid = true;
                _raceFinishTimeSeconds = 0f;
                _activeGateIndex = 0;
                _currentLap = 1;
                _collisionCount = 0;
                _droneArmed = false;
                Log.LogInfo("Drone reset started.");
            };
            fm.onPlayerDroneArmed += () =>
            {
                _droneArmed = true;
                Log.LogInfo("Drone armed.");
            };
            fm.onDroneCrashed += () =>
            {
                _collisionCount++;
                Log.LogInfo($"Drone crashed (collisions={_collisionCount}).");
            };
            fm.onDroneKilled += () =>
            {
                _collisionCount++;
                _raceValid = false;
                Log.LogInfo($"Drone killed (collisions={_collisionCount}).");
            };
            fm.onPlayerDroneBuilt += drone =>
            {
                AttachDroneCollisionRelay(drone);
            };
            cc.onLevelLoaded += level =>
            {
                _gateCentersPublished = false;
                _raceStarted = false;
                _raceCompleted = false;
                _raceValid = true;
                _activeGateIndex = 0;
                _currentLap = 1;
                _collisionCount = 0;
                _orderedCheckpointIds = ExtractOrderedCheckpointIds(cc.Race);
                _totalLaps = cc.Race != null ? Math.Max(1, cc.Race.requiredLaps) : 1;
                Log.LogInfo($"Level loaded: inRace={cc.InRace}, checkpoints={_orderedCheckpointIds.Count}, laps={_totalLaps}");
            };

            if (fm.CurrentDrone != null) AttachDroneCollisionRelay(fm.CurrentDrone);
            if (cc.InRace || cc.InInfiniteRace)
            {
                _orderedCheckpointIds = ExtractOrderedCheckpointIds(cc.Race);
                _totalLaps = cc.Race != null ? Math.Max(1, cc.Race.requiredLaps) : 1;
            }
        }

        private void AttachDroneCollisionRelay(object drone)
        {
            if (drone == null) return;
            try
            {
                var rbProp = drone.GetType().GetProperties(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance)
                    .FirstOrDefault(p => p.PropertyType == typeof(Rigidbody));
                var rb = rbProp?.GetValue(drone) as Rigidbody;
                if (rb != null && rb.gameObject.GetComponent<DroneCollisionRelay>() == null)
                {
                    rb.gameObject.AddComponent<DroneCollisionRelay>();
                }
            }
            catch (Exception ex)
            {
                Log.LogWarning($"Could not attach DroneCollisionRelay: {ex.Message}");
            }
        }

        internal void NotifyCollision(string otherName, float impulse)
        {
            // Ignore ground pad contact before race GO.
            if (!_raceStarted || _raceCompleted) return;
            if (impulse < 0.15f) return;
            _collisionCount++;
            Log.LogInfo($"Collision #{_collisionCount} with {otherName} (impulse={impulse:F2})");
        }

        internal void NotifyCountdownStarted(RaceCountdown cd)
        {
            if (cd == null) return;
            cd.onCountDownFinished -= OnCountdownFinished;
            cd.onCountDownFinished += OnCountdownFinished;
        }

        internal void OnCountdownFinished()
        {
            _raceStarted = true;
            _raceStartUnityTime = Time.time;
            Log.LogInfo($"Race GO! t={_raceStartUnityTime:F3}");
        }

        internal void NotifyCheckpointTriggered(RaceCheckpoint cp)
        {
            if (cp == null) return;
            int nGates = _orderedCheckpointIds.Count;
            int idx = _orderedCheckpointIds.IndexOf(cp.CheckpointID);
            if (nGates > 0 && idx != _activeGateIndex % nGates) return;

            if (!_raceStarted)
            {
                _raceStarted = true;
                _raceStartUnityTime = Time.time;
            }
            if (nGates > 0) _currentLap = Math.Max(_currentLap, _activeGateIndex / nGates + 1);
            _activeGateIndex++;
            Log.LogInfo($"Checkpoint triggered: {cp.CheckpointID} -> active_gate_index={_activeGateIndex} lap={_currentLap}/{_totalLaps}");
            // Complete immediately when crossing the final checkpoint on the final lap (non-infinite race).
            var cc = CurrentContentContainer.use;
            bool isInfinite = cc != null && cc.InInfiniteRace;
            if (!isInfinite && !_raceCompleted && nGates > 0 && _activeGateIndex >= nGates * _totalLaps)
            {
                NotifyRaceCompleted();
            }
        }

        internal void NotifyCheckpointMarkedNext(RaceCheckpoint cp, bool isNext)
        {
            if (!isNext || cp == null) return;
            var idx = _orderedCheckpointIds.IndexOf(cp.CheckpointID);
            if (idx >= 0)
            {
                int next = (_currentLap - 1) * _orderedCheckpointIds.Count + idx;
                if (next == _activeGateIndex + 1) _activeGateIndex = next;
            }
        }

        internal void NotifyLapDisplayed(int lap, int totalLaps)
        {
            _currentLap = Math.Max(1, lap);
            _totalLaps = Math.Max(1, totalLaps);
        }

        internal void NotifyRaceCompleted()
        {
            if (_raceCompleted) return;
            _raceCompleted = true;
            _raceFinishTimeSeconds = _raceStarted ? (Time.time - _raceStartUnityTime) : 0f;
            Log.LogInfo($"Race completed! finish_time={_raceFinishTimeSeconds:F3}s collisions={_collisionCount}");
            ObserveAndWriteRaceStatus();
        }

        // ==================== Race Status JSONL ====================

        private List<string> ExtractOrderedCheckpointIds(Race race)
        {
            var ids = new List<string>();
            if (race == null || race.checkPointPassages == null || race.checkPointPassages.Count == 0)
                return ids;

            var byUid = new Dictionary<string, RaceCheckpointPassage>();
            RaceCheckpointPassage start = null;
            foreach (var p in race.checkPointPassages)
            {
                if (p == null) continue;
                if (!string.IsNullOrEmpty(p.passageId)) byUid[p.passageId] = p;
                if (start == null && (p.passageType.ToString() == "Start" || p.passageType.ToString() == "StartFinish"))
                    start = p;
            }
            if (start == null) start = race.checkPointPassages[0];

            var visited = new HashSet<string>();
            var cur = start;
            while (cur != null && !visited.Contains(cur.passageId))
            {
                visited.Add(cur.passageId);
                if (!string.IsNullOrEmpty(cur.checkPointID))
                    ids.Add(cur.checkPointID);
                if (cur.passageType.ToString() == "Finish")
                    break;
                var nextId = (cur.nextPassageIDs != null && cur.nextPassageIDs.Count > 0) ? cur.nextPassageIDs[0] : null;
                if (string.IsNullOrEmpty(nextId) || !byUid.TryGetValue(nextId, out cur))
                    break;
            }
            return ids;
        }

        private void PublishGateCentersIfReady()
        {
            if (_gateCentersPublished || _statusWriter == null) return;
            var cc = CurrentContentContainer.use;
            if (cc == null || (!cc.InRace && !cc.InInfiniteRace)) return;

            var checkpoints = UnityEngine.Object.FindObjectsOfType<RaceCheckpoint>();
            if (checkpoints == null || checkpoints.Length == 0) return;

            var byId = new Dictionary<string, RaceCheckpoint>();
            foreach (var cp in checkpoints)
            {
                if (!string.IsNullOrEmpty(cp.CheckpointID) && !byId.ContainsKey(cp.CheckpointID))
                    byId[cp.CheckpointID] = cp;
            }

            if (_orderedCheckpointIds.Count == 0)
                _orderedCheckpointIds = ExtractOrderedCheckpointIds(cc.Race);

            var orderedList = _orderedCheckpointIds.Count > 0
                ? _orderedCheckpointIds.Where(id => byId.ContainsKey(id)).Select(id => byId[id]).ToList()
                : checkpoints.ToList();

            if (orderedList.Count == 0) return;

            var course = samples?.Course(orderedList.ToArray());
            if (course == null) return;
            _statusWriter.WriteLine(course);
            _gateCentersPublished = true;
            Log.LogInfo($"Published {orderedList.Count} live gate_centers to race-status.jsonl.");
        }

        private void ObserveAndWriteRaceStatus()
        {
            if (_statusWriter == null) return;
            var cc = CurrentContentContainer.use;
            if (cc == null || (!cc.InRace && !cc.InInfiniteRace)) return;

            PublishGateCentersIfReady();

            float elapsed = _raceStarted
                ? (_raceCompleted ? _raceFinishTimeSeconds : (Time.time - _raceStartUnityTime))
                : 0f;

            var line = string.Format(
                CultureInfo.InvariantCulture,
                "{{\"started\":{0},\"valid\":{1},\"completed\":{2},\"time_seconds\":{3:F6},\"active_gate_index\":{4},\"lap\":{5},\"total_laps\":{6},\"finish_time_seconds\":{7:F6},\"armed\":{8},\"collisions\":{9}}}",
                _raceStarted ? "true" : "false",
                _raceValid ? "true" : "false",
                _raceCompleted ? "true" : "false",
                elapsed,
                _activeGateIndex,
                _currentLap,
                _totalLaps,
                _raceFinishTimeSeconds,
                _droneArmed ? "true" : "false",
                _collisionCount);
            _statusWriter.WriteLine(line);
        }

        // ==================== UDP Control Server ====================

        private void StartUdpServer(int port)
        {
            _running = true;
            _udp = new UdpClient(new IPEndPoint(IPAddress.Loopback, port));
            _udp.Client.ReceiveTimeout = 200;
            _udpThread = new Thread(UdpLoop) { IsBackground = true, Name = "MiniflightBridgeUdp" };
            _udpThread.Start();
            Log.LogInfo($"UDP command bridge listening on 127.0.0.1:{port}");
        }

        private void UdpLoop()
        {
            var remote = new IPEndPoint(IPAddress.Any, 0);
            while (_running)
            {
                byte[] data;
                try
                {
                    data = _udp.Receive(ref remote);
                }
                catch (SocketException)
                {
                    continue;
                }
                catch (ObjectDisposedException)
                {
                    break;
                }
                catch
                {
                    continue;
                }

                if (data == null || data.Length < PacketSize || data[0] != Magic)
                    continue;

                byte cmd = data[3];
                float roll = BitConverter.ToSingle(data, 4);
                float pitch = BitConverter.ToSingle(data, 8);
                float yaw = BitConverter.ToSingle(data, 12);
                float throttle = BitConverter.ToSingle(data, 16);
                byte flags = data[20];
                bool armed = (flags & FlagArmed) != 0;

                if (cmd < CmdSticks || cmd > CmdDisarm) continue;

                lock (InputLock)
                {
                    if (cmd == CmdSticks)
                    {
                        InjectedRoll = Mathf.Clamp(roll, -1f, 1f);
                        InjectedPitch = Mathf.Clamp(pitch, -1f, 1f);
                        InjectedYaw = Mathf.Clamp(yaw, -1f, 1f);
                        InjectedThrottle = Mathf.Clamp(throttle, -1f, 1f);
                        if (armed && !InjectedArmed) ArmEdgePending = true;
                        else if (!armed && InjectedArmed) DisarmEdgePending = true;
                        InjectedArmed = armed;
                    }
                    else if (cmd == CmdArm)
                    {
                        InjectedRoll = 0f;
                        InjectedPitch = 0f;
                        InjectedYaw = 0f;
                        InjectedThrottle = -1f;
                        if (!InjectedArmed) ArmEdgePending = true;
                        InjectedArmed = true;
                    }
                    else if (cmd == CmdDisarm)
                    {
                        InjectedRoll = 0f;
                        InjectedPitch = 0f;
                        InjectedYaw = 0f;
                        InjectedThrottle = -1f;
                        if (InjectedArmed) DisarmEdgePending = true;
                        InjectedArmed = false;
                    }
                    LastCommandTicks = Stopwatch.GetTimestamp();
                }
            }
        }
    }

    internal class BridgeRunner : MonoBehaviour
    {
        private void Update()
        {
            Plugin.Instance?.Tick();
        }
    }

    internal class DroneCollisionRelay : MonoBehaviour
    {
        private void OnCollisionEnter(Collision collision)
        {
            if (Plugin.Instance == null || collision == null) return;
            Plugin.Instance.NotifyCollision(collision.gameObject != null ? collision.gameObject.name : "unknown", collision.impulse.magnitude);
        }
    }

    internal static class RewiredPatches
    {
        private static bool TryGetInjectedAxis(int actionId, out float value)
        {
            value = 0f;
            if (!Plugin.InputOverrideActive) return false;
            lock (Plugin.InputLock)
            {
                if (actionId == Plugin.ActionThrottle) { value = Plugin.InjectedThrottle; return true; }
                if (actionId == Plugin.ActionYaw) { value = Plugin.InjectedYaw; return true; }
                if (actionId == Plugin.ActionPitch) { value = Plugin.InjectedPitch; return true; }
                if (actionId == Plugin.ActionRoll) { value = Plugin.InjectedRoll; return true; }
            }
            return false;
        }

        private static bool TryGetInjectedAxisByName(string actionName, out float value)
        {
            value = 0f;
            if (!Plugin.InputOverrideActive || string.IsNullOrEmpty(actionName)) return false;
            var lower = actionName.ToLowerInvariant();
            lock (Plugin.InputLock)
            {
                if (lower.Contains("throttle")) { value = Plugin.InjectedThrottle; return true; }
                if (lower.Contains("yaw")) { value = Plugin.InjectedYaw; return true; }
                if (lower.Contains("pitch")) { value = Plugin.InjectedPitch; return true; }
                if (lower.Contains("roll")) { value = Plugin.InjectedRoll; return true; }
            }
            return false;
        }

        internal static void GetAxisByIdPostfix(int actionId, ref float __result)
        {
            if (TryGetInjectedAxis(actionId, out var val)) __result = val;
        }

        internal static void GetAxisByNamePostfix(string actionName, ref float __result)
        {
            if (TryGetInjectedAxisByName(actionName, out var val)) __result = val;
        }

        internal static void GetButtonByIdPostfix(int actionId, ref bool __result)
        {
            if (!Plugin.InputOverrideActive) return;
            if (Plugin.ActionArm >= 0 && actionId == Plugin.ActionArm)
            {
                lock (Plugin.InputLock) { __result = Plugin.InjectedArmed; }
            }
            else if (Plugin.ActionDisarm >= 0 && actionId == Plugin.ActionDisarm)
            {
                lock (Plugin.InputLock) { __result = !Plugin.InjectedArmed; }
            }
        }

        internal static void GetButtonByNamePostfix(string actionName, ref bool __result)
        {
            if (!Plugin.InputOverrideActive || string.IsNullOrEmpty(actionName)) return;
            if (string.Equals(actionName, "Arm", StringComparison.OrdinalIgnoreCase))
            {
                lock (Plugin.InputLock) { __result = Plugin.InjectedArmed; }
            }
            else if (string.Equals(actionName, "Disarm", StringComparison.OrdinalIgnoreCase))
            {
                lock (Plugin.InputLock) { __result = !Plugin.InjectedArmed; }
            }
        }

        internal static void GetButtonDownByIdPostfix(int actionId, ref bool __result)
        {
            if (!Plugin.InputOverrideActive) return;
            if (Plugin.ActionArm >= 0 && actionId == Plugin.ActionArm)
            {
                lock (Plugin.InputLock)
                {
                    if (Plugin.ArmEdgePending) { Plugin.ArmEdgePending = false; __result = true; }
                }
            }
            else if (Plugin.ActionDisarm >= 0 && actionId == Plugin.ActionDisarm)
            {
                lock (Plugin.InputLock)
                {
                    if (Plugin.DisarmEdgePending) { Plugin.DisarmEdgePending = false; __result = true; }
                }
            }
        }

        internal static void GetButtonDownByNamePostfix(string actionName, ref bool __result)
        {
            if (!Plugin.InputOverrideActive || string.IsNullOrEmpty(actionName)) return;
            if (string.Equals(actionName, "Arm", StringComparison.OrdinalIgnoreCase))
            {
                lock (Plugin.InputLock)
                {
                    if (Plugin.ArmEdgePending) { Plugin.ArmEdgePending = false; __result = true; }
                }
            }
            else if (string.Equals(actionName, "Disarm", StringComparison.OrdinalIgnoreCase))
            {
                lock (Plugin.InputLock)
                {
                    if (Plugin.DisarmEdgePending) { Plugin.DisarmEdgePending = false; __result = true; }
                }
            }
        }
    }

    internal static class RacePatches
    {
        internal static void CountdownStartPostfix(RaceCountdown __instance)
        {
            Plugin.Instance?.NotifyCountdownStarted(__instance);
        }

        internal static void CheckpointTriggerPostfix(RaceCheckpoint __instance)
        {
            Plugin.Instance?.NotifyCheckpointTriggered(__instance);
        }

        internal static void CheckpointMarkNextPostfix(RaceCheckpoint __instance, bool isNext)
        {
            Plugin.Instance?.NotifyCheckpointMarkedNext(__instance, isNext);
        }

        internal static void DisplayLapPostfix(int lap, int totalLaps)
        {
            Plugin.Instance?.NotifyLapDisplayed(lap, totalLaps);
        }

        internal static void RaceFinishedPanelPostfix()
        {
            Plugin.Instance?.NotifyRaceCompleted();
        }

        internal static void PropHitPostfix(float __result)
        {
            if (__result > 0.05f) Plugin.Instance?.NotifyCollision("propeller_hit", __result);
        }
    }
}
