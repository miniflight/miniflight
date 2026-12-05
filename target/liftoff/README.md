# Liftoff

Place or link the full macOS `Liftoff.app` bundle in `target/liftoff/.runtime/Liftoff`
beside the BepInEx 5 launcher and its `BepInEx/core` directory. Build the local plugin
against that game's assemblies.

```sh
runtime="$PWD/target/liftoff/.runtime/Liftoff"
dotnet build target/liftoff/LiftoffBridge.csproj -c Release \
  "-p:ManagedDir=$runtime/Liftoff.app/Contents/Resources/Data/Managed" \
  "-p:BepInExCoreDir=$runtime/BepInEx/core" \
  "-p:BaseIntermediateOutputPath=$runtime/build/obj/" -o "$runtime/build"
mkdir -p "$runtime/BepInEx/plugins"
cp "$runtime/build/LiftoffBridge.dll" "$runtime/BepInEx/plugins/"
```

Place an `aigpgate` asset bundle next to the launcher to replace fabric arches on
the loaded race. The Unity plugin applies the replacement when it reads the course.

From the repository root, fly one Field Day lap using the published course and vehicle pose.

```sh
python3.11 -m pip install -e ".[planning]"
python3.11 -m examples.liftoff
```

`native.launch(run_dir=..., menu=...)` returns the process, pose and race paths,
and the stick port. Bind `client.SimulatorClient(pose_file, control_port, rate_scale=...)`
to a `Vehicle` and use `miniflight.run`. The signed rate scales calibrate the selected
drone's controller response in rad/s per unit stick.

| Wire | AI-GP | Liftoff |
| --- | --- | --- |
| Motion and attitude | MAVLink pose packets, where available | Unity rigidbody samples. Both adapters return `State.motion` and `State.attitude`. |
| IMU and camera | MAVLink IMU and camera datagrams | The pose feed fills only motion and attitude. |
| Control | MAVLink rate, motor, position and velocity commands | `BodyRates` is translated to calibrated stick values on loopback UDP. |
| Course and scoring | Native race observations | Native checkpoint events and ground-truth gate geometry in `race-status.jsonl`, alongside the pose stream. |
