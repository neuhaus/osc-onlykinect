# OnlyKinect VRChat OSC Trackers

A standalone companion for [OnlyKinect](https://github.com/Adixqa/OnlyKinect). It reads the tracked skeleton through OnlyKinect's public C API and sends VRChat OSC Trackers messages over UDP. It drives the local avatar only.

## Requirements

- An installed OnlyKinect shared library and `OnlyKinect.h`, built with a Kinect backend.
- CMake 3.16+ and a C++17 compiler.

On Apple Silicon, build and install OnlyKinect with its Metal depth pipeline as described in OnlyKinect's `BUILDING.md`.

## Build

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DONLYKINECT_PREFIX=/path/to/onlykinect/install
cmake --build build -j
ctest --test-dir build --output-on-failure
```

`ONLYKINECT_PREFIX` must contain `include/OnlyKinect.h` and `lib/libonlykinect` (or the platform equivalent). `ONLYKINECT_INCLUDE_DIR` and `ONLYKINECT_LIBRARY` can be set directly instead.

The build produces `build/oscok` and the `osc_tests` unit suite. Set `-DONLYKINECT_OSC_BUILD_TESTS=OFF` to skip tests.

## Use

See [VRCHAT_OSC.md](VRCHAT_OSC.md) for Quest/VRChat configuration, sender commands, calibration and tuning.

## Releases

Publishing a GitHub release runs the **Release** workflow on an Apple Silicon runner. It builds against pinned OnlyKinect Metal support, tests `oscok`, and attaches `oscok-macos-arm64.tar.gz`, its SHA-256 file and a signed build-provenance attestation. Running the workflow manually uploads the archive as a workflow artifact without attaching it to a release.

After downloading the archive and checksum into the same directory:

```bash
shasum -a 256 -c oscok-macos-arm64.tar.gz.sha256
gh attestation verify oscok-macos-arm64.tar.gz \
  --repo OWNER/REPO \
  --signer-workflow OWNER/REPO/.github/workflows/release.yml
```

The attestation identifies the repository, tagged commit and workflow that built the archive. It is build provenance, not a guarantee that another macOS or Homebrew version will reproduce the same bytes.
