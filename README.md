# oscok - a OSC VRChat Tracker using OnlyKinect

You want full body tracking in VRChat. You have:

- an Apple Silicon Mac (M1 or newer), a Windows or a Linux PC
- a Kinect V2 (*Xbox One Kinect Sensor*) with its USB adapter and power supply, or a Kinect V1 (*Xbox 360 Kinect*) with its power/USB adapter
- a VR headset or PC running VRChat on the same network as the Kinect PC

You've come to the right place!

`oscok` uses [OnlyKinect](https://github.com/Adixqa/OnlyKinect) to read the tracked skeleton through its public C API and sends VRChat OSC Trackers messages over UDP.

## Download and verify

Download `oscok-macos-arm64.tar.gz` and `oscok-macos-arm64.tar.gz.sha256` from the repository's **Releases** page into the same directory:

```bash
shasum -a 256 -c oscok-macos-arm64.tar.gz.sha256
gh attestation verify oscok-macos-arm64.tar.gz \
  --repo OWNER/REPO \
  --signer-workflow OWNER/REPO/.github/workflows/release.yml
xattr -d com.apple.quarantine oscok-macos-arm64.tar.gz 2>/dev/null || true
tar -xzf oscok-macos-arm64.tar.gz
./oscok-macos-arm64/oscok --help
```

The archive contains `oscok` and the libraries it needs. Keep them together in the extracted directory.

For a Kinect V1 (*Xbox 360 Kinect*), download `oscok-macos-arm64-kinect1.tar.gz` and `oscok-macos-arm64-kinect1.tar.gz.sha256` instead. It has the same layout and verification commands, with `oscok-macos-arm64-kinect1` substituted for `oscok-macos-arm64`. This arm64 macOS build enables OnlyKinect's V1 backend and excludes V2. It is built and unit-tested, but has not been tested with Kinect V1 hardware.

Experimental `oscok-windows-x64-UNTESTED.zip` and `oscok-linux-x86_64-UNTESTED.tar.gz` builds may also be available on the Releases page. They are compiled by CI but have not been tested with a Kinect or VRChat.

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

## Calibrate

1. Stand 1.5–3 m in front of the Kinect, facing it with your whole body visible, until `oscok` reports a selected person.
2. In VRChat open **Calibrate FBT**, align with your avatar in a T-pose and press both triggers.
3. If trackers are offset or facing backwards, use **Auto-Center OSC Trackers** under **Settings > Tracking & IK**.

Tuning: `--scale 0.9` adjusts proportions, `--yaw 180` is the default for facing the Kinect, and `--min-confidence` suppresses uncertain joints. Run `./oscok --help` for all options.

OSC Trackers drive only the local player's avatar. `oscok` does not send avatar parameters or input commands.

## Building from source

See [BUILD.md](BUILD.md) for build, test and release instructions.
