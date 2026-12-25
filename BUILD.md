# Building oscok from source

Most users should download a release binary. Build from source for development or a custom dependency setup.

## Requirements

- An installed OnlyKinect shared library and `OnlyKinect.h`, built with a Kinect backend.
- CMake 3.16+ and a C++17 compiler.

On Apple Silicon, build and install OnlyKinect with its Metal depth pipeline as described in OnlyKinect's `BUILDING.md`. Use the [Metal support branch](https://github.com/neuhaus/OnlyKinect/tree/feature/freenect2-metal-pipeline) until it is merged. The examples below assume OnlyKinect is installed in `../onlykinect/install`.

## Build

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DONLYKINECT_PREFIX=../onlykinect/install
cmake --build build -j
ctest --test-dir build --output-on-failure
```

`ONLYKINECT_PREFIX` must contain `include/OnlyKinect.h` and `lib/libonlykinect` (or the platform equivalent). `ONLYKINECT_INCLUDE_DIR` and `ONLYKINECT_LIBRARY` can be set directly instead.

The build produces `build/oscok` and the `osc_tests` unit suite. Set `-DONLYKINECT_OSC_BUILD_TESTS=OFF` to skip tests.

Run the locally built binary with the same commands as the release binary, for example:

```bash
./build/oscok --target <quest-ip>
```

## Releases

Publishing a GitHub release runs the **Release** workflow. On Apple Silicon it builds against pinned OnlyKinect Metal support, tests `oscok`, bundles its runtime libraries, and attaches `oscok-macos-arm64.tar.gz`, its SHA-256 file and a signed build-provenance attestation.

A separate `macos-arm64-kinectv1-untested` job builds libfreenect v0.7.5 and OnlyKinect with `ONLYKINECT_ENABLE_V1=ON` and `ONLYKINECT_ENABLE_V2=OFF`, then attaches `oscok-macos-arm64-UNTESTED-kinectv1.tar.gz`, its checksum and provenance attestation. Its compile, unit tests and bundled executable have passed locally, but it has not been tested with Kinect V1 hardware.

The workflow also builds experimental, untested assets for Linux x86-64 and Windows x64 using OnlyKinect's platform installers, including runtime libraries where applicable. These jobs are build smoke tests only and have not been exercised with Kinect hardware or VRChat:

- `linux-x86_64-untested` runs `install_linux.sh --no-v1` and produces the Kinect V2-only `oscok-linux-x86_64-UNTESTED.tar.gz`.
- `linux-x86_64-kinectv1-untested` runs `install_linux.sh --no-v2` and produces the Kinect V1-only `oscok-linux-x86_64-UNTESTED-kinectv1.tar.gz`.
- `windows-x64-untested` runs `install_windows.ps1` with both backends enabled and produces the single `oscok-windows-x64-UNTESTED.zip`, which supports Kinect V1 and V2.

Running the workflow manually uploads all archives as workflow artifacts without attaching them to a release.

The attestation identifies the repository, tagged commit and workflow that built the archive. It is build provenance, not a guarantee that another macOS or Homebrew version will reproduce the same bytes.
