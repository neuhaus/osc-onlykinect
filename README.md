# oscok - a OSC VRChat Tracker using OnlyKinect

You want full body tracking in [VRChat using OSC](https://docs.vrchat.com/docs/osc-overview). You have:

- an Apple Silicon Mac (M1 or newer), a Windows or a Linux PC
- a Kinect V2 (*Xbox One Kinect Sensor*) with its USB adapter and power supply, or a Kinect V1 (*Xbox 360 Kinect*) with its power/USB adapter
- a VR headset or PC running VRChat on the same network as the Kinect PC

You've come to the right place!

`oscok` uses [OnlyKinect](https://github.com/Adixqa/OnlyKinect) to read the tracked skeleton through its public C API and sends VRChat OSC Trackers messages over UDP.

## Download and verify

Download one release archive for your platform and Kinect model from the repository's **Releases** page, plus its matching `.sha256` file, into the same directory.

- **Apple Silicon Mac:** the standard `macos-arm64` build targets Kinect V2. The separate `UNTESTED-kinectv1` build targets Kinect V1 (*Xbox 360 Kinect*), enabling OnlyKinect's V1 backend and excluding V2.
- **Linux x86-64:** the standard `UNTESTED` build targets Kinect V2. The separate `UNTESTED-kinectv1` build targets Kinect V1 only.
- **Windows x64:** the single `UNTESTED` build includes both Kinect V1 and V2 backends.

Only the Apple Silicon for Kinect V2 has been tested. Please provide feedback for the other builds in particular!

For example, download the macOS arm64 Kinect V2 archive and verify it. On Linux, use `sha256sum --check` instead of `shasum`:

```bash
REPO=neuhaus/osc-onlykinect
FILE=oscok-macos-arm64.tar.gz
curl -fLO "https://github.com/$REPO/releases/latest/download/$FILE"
curl -fLO "https://github.com/$REPO/releases/latest/download/$FILE.sha256"
shasum -a 256 -c "$FILE.sha256"
gh attestation verify "$FILE" \
  --repo "$REPO" \
  --signer-workflow "$REPO/.github/workflows/release.yml"
xattr -d com.apple.quarantine "$FILE" 2>/dev/null || true
tar -xzf "$FILE"
```

On Windows, verify the hash with `Get-FileHash -Algorithm SHA256` and extract with `Expand-Archive`. `gh attestation verify` also accepts the Windows zip.

Each archive contains `oscok` (or `oscok.exe` on Windows) and the libraries it needs. Keep them together in the extracted directory.

## Configure VRChat

1. Connect the target device running VRChat and this PC to the same local network.
2. Note the target's IP address or hostname. For a standalone headset like the Quest 3, the Wi-Fi IP address is under **Settings > Wi-Fi > connected network**.
3. In VRChat open the Action Menu: **Options > OSC > Enabled**.
4. Open the Quick Menu: **Settings > Tracking & IK > Allow Full Body Tracking**.

## Run

From the extracted directory:

```bash
./oscok --target <target-host-or-ip>
```

`--target` is the IP address or hostname of the device running VRChat. The default sends hip, both feet and the head alignment reference. UDP port 9000 is the default.

Add more trackers only when they improve stability:

```bash
./oscok --target <target-host-or-ip> --trackers hip,feet,chest
./oscok --target <target-host-or-ip> --trackers all
```

Check the generated OSC messages without sending anything over the network:

```bash
./oscok --print --once
```

With `--print`, standard output is tab-separated: a header row followed by one row per tracked frame. The first columns are `frame`, `person` and `status`. Each selected tracker then has `x`, `y`, `z` position columns in metres and `rx`, `ry`, `rz` rotation columns in degrees (MediaPipe head rotation is yaw-only). Values use four decimal places, and cells with no valid pose are empty. When no person is detected, `oscok` writes one row with status `no_person` and stays quiet until a person is tracked again. Diagnostics and periodic counters go to standard error, so `stdout` remains TSV.

## MediaPipe Pose webcam backend (experimental)

`tools/mediapipe` is a separate Python camera alternative to the OnlyKinect-backed C++ `oscok`. It runs MediaPipe Pose Landmarker on one RGB image and sends the same VRChat OSC tracker slots. The image can come from a webcam or from the Kinect V2 RGB camera.

On this Mac the environment and official full model are already installed under `build-mediapipe-venv` and `build-mediapipe/models`. To recreate them elsewhere with Homebrew Python:

```bash
brew install python
tools/mediapipe/setup.sh
```

Show the tracked 2D skeleton over the camera image, with estimated 3D hip, chest, and arm rotations shown in the window:

```bash
tools/mediapipe/oscok-mediapipe-preview
```

Press `q` or `Esc` to close it. To preview and send tracking to VRChat simultaneously:

```bash
tools/mediapipe/oscok-mediapipe-preview --target <vrchat-host-or-ip>
```

To use the Kinect V2 instead of the webcam, add `--camera kinect`:

```bash
tools/mediapipe/oscok-mediapipe-preview --camera kinect
tools/mediapipe/oscok-mediapipe-preview --camera kinect --target <vrchat-host-or-ip>
tools/mediapipe/oscok-mediapipe --camera kinect --target <vrchat-host-or-ip>
```

This path loads the patched OnlyKinect library from `build-fixed/dist/onlykinect-preview` and requests RGB frames from `okStream_GetColorFrame`. Those frames are 512x424 and registered to depth by OnlyKinect. With the default `--depth-correction auto`, the bridge also reads the measured 16-bit depth frame and camera intrinsics: each MediaPipe 2D joint is back-projected at its Kinect depth to obtain its position. A joint with missing/invalid depth falls back to MediaPipe's RGB-only world estimate. `--depth-correction off` disables this fusion. Kinect depth is not used by `oscok-mediapipe` with a webcam source and OnlyKinect's own skeleton estimator is not used. `--kinect-library <dylib>` overrides the library path and `--kinect-pipeline auto|cpu|metal` selects the OnlyKinect V2 depth pipeline used while capturing (`auto` picks Metal when built). After a previous run's macOS reset, allow several seconds before opening the Kinect again.

The default tracker set is `hip,feet,head`, matching `oscok`: VRChat reconstructs the arms itself, so movements of your hands and elbows will not be followed closely. To also send MediaPipe's upper-arm (elbow) and other poses, add `--trackers hip,feet,elbows` or `--trackers all`. MediaPipe does not directly track hands. Sending noisy or inaccurate extra trackers can make VRChat's IK worse; try hip and feet first, then add elbows/knees/chest as needed. For example:

```bash
tools/mediapipe/oscok-mediapipe-preview --camera kinect --target <vrchat-host-or-ip> --trackers hip,feet,elbows
```

To send without a window, or print TSV instead:

```bash
tools/mediapipe/oscok-mediapipe --target <vrchat-host-or-ip>
tools/mediapipe/oscok-mediapipe --print --once
```

It supports `--trackers`, `--yaw`, `--scale`, `--min-confidence`, `--port`, and `--once`. Additional options are `--camera <index-or-video|kinect>`, `--mirror`, `--model <path>`, `--width`, `--height`, and `--fps`. The default camera is index `0`, and the default minimum landmark visibility/presence is `0.5`.

MediaPipe returns RGB-derived metric world landmarks. Only one person is tracked. MediaPipe's hip is the origin of its world coordinates, so the bridge places it at standing height `--hip-height 0.9` metres with a small default `--camera-distance 0.0` offset. Joints closer to the camera map toward VRChat's forward +z direction. A forward/back sign swap in another MediaPipe-to-VRChat OSC project is documented in [that project's issue #74](https://github.com/ju1ce/Mediapipe-VR-Fullbody-Tracking/issues/74), but our default mapping was verified to move in the correct direction and is **not** inverted. `--invert-depth` is available only for a receiver that expects the opposite Z direction. If your avatar is taller/shorter or calibrated around a different origin, adjust `--hip-height` and `--camera-distance` (positive moves the skeleton backward), then recalibrate FBT. For testing a hip position discrepancy without moving feet, chest or head, use `--hip-z-offset -0.05` (metres). It adds only to the transmitted hip Z: positive shifts toward +Z, negative toward −Z; the default is `0.0`. This is a calibration/tuning aid rather than a change to MediaPipe's estimate. Chest position and foot positions are approximated from shoulders and heel/foot-index landmarks. Head position uses the ear midpoint (falling back to the nose). Its yaw is estimated from the nose relative to the ears, or the torso when unavailable, and sent with zero pitch/roll as a yaw-alignment reference for VRChat.

With a webcam, MediaPipe's estimated shoulder depth varies with arm position and can report roughly 10–15° of forward torso tilt even while standing upright; see [MediaPipe issue #1988](https://github.com/google-ai-edge/mediapipe/issues/1988), where users report similar depth-axis bias with `pose_world_landmarks`. The default therefore sends only **yaw** for the hip and chest rotations; pitch/roll are zero so VRChat IK does not push the pelvis forward. Yaw, arm rotations, and joint positions remain active. Pass `--torso-tilt` to send the full estimated hip/chest pitch and roll instead (or when using measured Kinect depth). As with `oscok`, rotations are inferred from joint positions, so independent shoulder/pelvis twist is limited by what MediaPipe estimates. On macOS, allow Camera access for the terminal application running Python.

## Exit codes and restarting

- `0`: normal completion (for example `--once`) or shutdown by Ctrl+C / `SIGTERM`.
- `1`: retryable failure, including no Kinect at startup or the Kinect stream stopping unexpectedly.
- `2`: invalid command-line arguments.

To keep running across a lost Kinect connection until you interrupt it:

```bash
TARGET=<target-host-or-ip>
while true; do
  ./oscok --target "$TARGET"
  status=$?
  [ "$status" -eq 1 ] || break
  echo "oscok exited with $status; retrying..." >&2
  sleep 2
done
```

## Calibrate

1. Stand 1.5–3 m in front of the Kinect, facing it with your whole body visible, until `oscok` reports a selected person.
2. In VRChat open **Calibrate FBT**, align with your avatar in a T-pose and press both triggers.
3. If trackers are offset or facing backwards, use **Auto-Center OSC Trackers** under **Settings > Tracking & IK**.

Tuning: `--scale 0.9` adjusts proportions, `--yaw 180` is the default for facing the Kinect, and `--min-confidence` suppresses uncertain joints. Run `./oscok --help` for all options.

Rotations are estimated from Kinect joint positions; OnlyKinect does not provide body-tracker orientations. Torso yaw prefers the hip line and falls back to the shoulder line when the hips are foreshortened or low-confidence; chest yaw does the reverse. Near-straight elbows ignore tiny forearm bends that would otherwise make the upper-arm rotation jump. Twisting the pelvis independently while the hip line points along the camera's depth axis, and twist around a straight upper arm, are not observable by this method. A reliable part rotation still requires the relevant side of the body to be visible to the Kinect.

OSC Trackers drive only the local player's avatar. `oscok` does not send avatar parameters or input commands.

## Building from source

See [BUILD.md](BUILD.md) for build, test and release instructions.
