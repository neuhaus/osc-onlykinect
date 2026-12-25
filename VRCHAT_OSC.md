# VRChat OSC Trackers

`onlykinect_osc` sends OnlyKinect's skeleton to VRChat as OSC Trackers over UDP. It drives the local avatar only.

## Build

Build and install OnlyKinect first, then point this project at that install:

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DONLYKINECT_PREFIX=/path/to/onlykinect/install
cmake --build build -j
```

On Apple Silicon, use the OnlyKinect Metal branch with `hbmartin/tap/libfreenect2-metal` as described in its `BUILDING.md`.

## VRChat on Quest 3

1. Connect the Quest and this PC to the same local network.
2. Find the Quest Wi-Fi IP address under **Settings > Wi-Fi > connected network**.
3. In VRChat open the Action Menu: **Options > OSC > Enabled**.
4. Open the Quick Menu: **Settings > Tracking & IK > Allow Full Body Tracking**.

## Run

```bash
./build/onlykinect_osc --target <quest-ip>
```

The default sends hip, both feet and the head alignment reference. UDP port 9000 is the default.

Start with fewer trackers if the avatar is unstable; add more only when they improve it:

```bash
./build/onlykinect_osc --target <quest-ip> --trackers hip,feet,chest
./build/onlykinect_osc --target <quest-ip> --trackers all
```

Check OSC output without sending: `./build/onlykinect_osc --print --once`.

## Calibrate

1. Stand 1.5–3 m in front of the Kinect, facing it with your whole body visible, until the sender reports a selected person.
2. In VRChat open **Calibrate FBT**, align with your avatar in a T-pose and press both triggers.
3. If trackers are offset or facing backwards, use **Auto-Center OSC Trackers** under **Settings > Tracking & IK**.

Tuning: `--scale 0.9` adjusts proportions; `--yaw 180` is the default for facing the Kinect; `--min-confidence` suppresses uncertain joints. Run `./build/onlykinect_osc --help` for all options.

VRChat's OSC Trackers input is limited to the local player's eight tracker slots plus optional head alignment data. This sender does not send avatar parameters or input commands.
