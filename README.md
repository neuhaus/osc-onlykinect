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

The build produces `build/onlykinect_osc` and the `osc_tests` unit suite. Set `-DONLYKINECT_OSC_BUILD_TESTS=OFF` to skip tests.

## Use

See [VRCHAT_OSC.md](VRCHAT_OSC.md) for Quest/VRChat configuration, sender commands, calibration and tuning.
