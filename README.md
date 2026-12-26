# Simple Sketch

[![CI](https://github.com/sumercan/SimpleSketch/actions/workflows/ci.yml/badge.svg)](https://github.com/sumercan/SimpleSketch/actions/workflows/ci.yml)

*[Türkçe](README.tr.md)*

Simple Sketch is a parametric 2D CAD / technical drawing app for Android. You
draw with your finger and then pin the geometry down with constraints:
coincident points, lengths, angles, tangency, symmetry and more. A
constraint solver keeps the drawing consistent while you drag it. The result
can be exported as DXF for CNC work.

The goal is **CNC-grade precision**: all geometry is stored and solved in
`double`, entered dimensions are kept exactly as typed, and the target
accuracy is 0.001 mm. Nothing is rounded on the way to the DXF file.

> **Languages:** English and Turkish. The app follows the system language
> (Turkish on a Turkish device, English otherwise); you can also pick one
> with the globe button on the start screen.

## Screenshots

▶ **[Watch the 1-minute video](https://youtu.be/2Z0NQeincsI)**: draw, constrain, drag a mechanism, export DXF.

<p>
  <img src="docs/screenshots/part-rocker-arm.png" width="160" alt="Rocker arm: fully constrained part (green) with tangent arcs and dimensions">
  <img src="docs/screenshots/constraint-list.png" width="160" alt="Constraint list panel">
  <img src="docs/screenshots/view-card.png" width="160" alt="View card: ruler, grid, snap, ortho and construction line toggles">
  <img src="docs/screenshots/polar-array-flange.png" width="160" alt="Flange with a 7-hole polar pattern">
  <img src="docs/screenshots/spur-gear.png" width="160" alt="Spur gear profile">
  <img src="docs/screenshots/hold-menu.png" width="160" alt="Press-and-hold menu: undo, redo and select">
  <img src="docs/screenshots/grid-move-delete.png" width="160" alt="Grid on, a selected circle with its move arrows and trash can">
  <img src="docs/screenshots/settings-backgrounds.png" width="160" alt="Settings: twelve drawing background colors">
</p>

Left to right: a fully constrained part (green = fully constrained), the
constraint list, the View card, a flange with a 7-hole polar pattern, and a spur gear profile
(construction lines hidden).

## Features

- **Drawing tools:** line, polyline, rectangle, polygon, arc, circle, ellipse, point.
- **Dimensions while drawing:** draw a line, circle or rectangle, tap the number
  shown at the bottom and type its exact size. You can also type the X / Y
  position of a point or of a shape's first point. Skip the numbers and just
  keep drawing, or turn them off in Settings.
- **Editing:** trim, extend, fillet, chamfer, offset, mirror, array, rotate, scale, box selection.
- **Geometric constraints:** coincident, point on shape, horizontal, vertical,
  parallel, tangent, equal length, equal radius, concentric, symmetric, fixed point.
- **Dimensional constraints:** length, radius, horizontal / vertical / direct distance, angle.
- **Live solving:** a global Levenberg–Marquardt solver with sparse Jacobians.
  Dragging a constrained sketch moves it like a real mechanism (linkages,
  cranks, sliders), and the sketch reports when it is fully constrained.
- **Snap, ortho and grid**, undo / redo, multiple projects with autosave.
- **DXF export** (R12), verified with an independent reader ([ezdxf](https://ezdxf.mozman.net/)):
  coordinates round-trip bit-for-bit and no constraint is broken by the export.
- **Private bug reports:** no server, no internet permission, no analytics SDK.
  A report is a zip handed to the Android share menu; you choose whether and where to send it.

## Architecture

| Layer | Technology | Location |
|---|---|---|
| UI | Kotlin, Material components | `app/src/main/java/` |
| Bridge | JNI | `native-lib.cpp`, `NativeLib.kt` |
| Drawing engine and solver | C++17 | `app/src/main/cpp/` |
| Rendering | OpenGL ES 3.0 | `app/src/main/cpp/rendering/`, `core/` |

[`CODEMAP.md`](CODEMAP.md) maps every source file to its role and its main
functions. Inside `app/src/main/cpp/`:

- `constraints/`: constraint types and the solver (`solver/ConstraintResiduals.cpp` holds the equations).
- `drawing/`: the drawing tools.
- `editing/`: the editing tools.
- `storage/`: JSON save/load, undo history and the DXF exporter.

## Building

Requirements:

- Android Studio (recent), with the Android SDK (compileSdk 36) and NDK.
- CMake 3.22.1, installed from the SDK Manager.
- A device or emulator running Android 7.0 (API 24) or newer.

```bash
./gradlew :app:assembleDebug
```

If `JAVA_HOME` is not set, point it at the JDK bundled with Android Studio
(`<android-studio>/jbr`).

**Release signing (optional).** Release builds are signed only if
`local.properties`, which is not in version control, defines these keys.
Without them the release build is unsigned.

```properties
RELEASE_STORE_FILE=/path/to/keystore.jks
RELEASE_STORE_PASSWORD=...
RELEASE_KEY_ALIAS=...
RELEASE_KEY_PASSWORD=...
```

## Tests

GitHub Actions (`.github/workflows/ci.yml`) runs the solver tests (normal and
AddressSanitizer builds) and the Android debug build on every push to `main`
and on pull requests.

The solver and the editing tools are tested on the desktop, with no device and no
GPU needed. The real C++ sources are compiled against no-op GL/Android stubs.

```bash
cd tests/solver_test
./build_and_run.sh          # ~750 tests, ~9,600 checks
./build_and_run_asan.sh     # same suite under AddressSanitizer
./test_solver --only <test_name>
```

The tests need Linux and `g++` with C++17. Besides unit tests, the suite holds about
a hundred classic mechanisms drawn and dragged through their full range:
Watt, Chebyshev, Peaucellier, Hart and Kempe linkages, Walschaerts valve gear
and others. Each one is checked against an independent analytic solution.

More tools are in `tools/`:

- `tools/fuzz.sh`: random UI-session generator.
- `tools/metamorphic.sh`: compares each session with its mirrored and rotated copies.
- `tools/coverage.sh`: coverage report.
- `tools/dxf_verify.py`: DXF check with an external reader.
- `tools/strings_table.py`: the single source of UI strings (English + Turkish);
  it generates `res/values/strings.xml` and `res/values-tr/strings.xml`.
  Messages coming from the C++ core are written as `TR("Türkçe", "English")`
  in place (`app/src/main/cpp/utils/Lang.h`).

Most developer notes and code comments are written in Turkish.

## License

Simple Sketch is free software, released under the
[GNU General Public License v3.0](LICENSE).

It bundles [GLM](https://github.com/g-truc/glm) and
[nlohmann/json](https://github.com/nlohmann/json), both under the MIT license.
See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
