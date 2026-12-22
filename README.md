# Xovium Model Editor

[![CI](https://github.com/Xovium-Tech/xovium-model-editor/actions/workflows/ci.yml/badge.svg)](https://github.com/Xovium-Tech/xovium-model-editor/actions/workflows/ci.yml)
[![Latest release](https://img.shields.io/github/v/release/Xovium-Tech/xovium-model-editor)](https://github.com/Xovium-Tech/xovium-model-editor/releases/latest)

A C++ desktop vehicle and world editor with a headless model converter for Xovium. Open an existing vehicle or import a 3D asset, attach sensors, move and rotate their mounting points in 3D, and save a portable `.xovmodel` project or export simulator assets.

## Supported formats and platforms

The supported desktop build is **Ubuntu 24.04 x86-64**, with an OpenGL 3.3 display. Imports include SDF vehicle models and Assimp-supported OBJ, DAE, STL, FBX, glTF and GLB meshes. Mesh format support depends on the installed Assimp version; unsupported SDF constructs produce an import error or an explicit import note.

| Export target | Output and sensor support |
| --- | --- |
| Gazebo Harmonic / Jetty | Model SDF, model.config, local resources and world-system setup. Native sensor definitions; existing vehicle joints and plugins are retained. |
| Isaac Sim / lightweight Isaac viewer | USD meshes, mounting hierarchy and camera prims. RGB cameras include Xovium streaming attributes. Other sensor definitions remain in metadata. |
| Unreal Engine | OBJ meshes, scene description and Unreal Editor Python importer for visual meshes and cameras. |
| FlightGear | AC3D visual model, XML wrapper and sensor metadata. |

Every export contains `report.json` describing native components, retained metadata and required runtime integration. Exporting a sensor definition does not automatically connect it to PX4 or implement its measurements in another simulator.

## 1. Dependencies

```bash
sudo apt update
sudo apt install build-essential cmake git python3 pkg-config libassimp-dev libpng-dev libtinyxml2-dev libarchive-dev \
  libx11-dev libxrandr-dev libxi-dev libxcursor-dev libxinerama-dev libgl1-mesa-dev
```

Zenity is optional for native file dialogs (`sudo apt install zenity`); paths can also be entered directly. Build scripts download pinned raylib, Dear ImGui, rlImGui, ImGuizmo and nlohmann/json sources. They do not install system packages or require Blender, Isaac, Unreal or Gazebo to run the editor. Python is used only by the build dependency bootstrap. The editor and model conversion backend run as compiled C++ programs; Unreal exports include a Python script for Unreal Editor’s own scripting interface.

## 2. Get the source and build

```bash
git clone https://github.com/Xovium-Tech/xovium-model-editor.git
cd xovium-model-editor
./build.sh
```

The editor, `xovium-model-tool` and `mesh-import` are built in `.build/cmake`. To keep build outputs elsewhere:

```bash
XOVIUM_BUILD_DIR=../xov-tests/model-editor/build \
XOVIUM_DEPS_DIR=../xov-tests/model-editor/deps ./build.sh
```

Use the same environment variables with `run.sh` when using a custom build directory. The launcher checks source and binary content hashes, reusing a current build without Python or compiler tools. Changed sources, missing executables or modified binaries trigger a rebuild; documentation-only edits do not.

For a converter without a desktop or display dependencies:

```bash
./build.sh --backend-only
.build/backend/xovium-model-tool --root "$PWD" --help
```

This builds only the model tool and mesh importer, and downloads only nlohmann/json. It needs the common build packages above, without the X11/OpenGL packages. `run.sh --cli` reuses current desktop command line tools when available, otherwise builds this headless configuration. CMake also accepts `-DXOVIUM_BUILD_GUI=OFF`.

To stage compiled runtime files separately from the sources:

```bash
cmake --install .build/backend --prefix /path/to/model-tool --component Runtime
/path/to/model-tool/bin/xovium-model-tool \
  --root /path/to/model-tool/share/xovium-model-editor catalog
```

The runtime contains the two executables and `backend/sensors.json`, plus the JSON schema and license notices. Keep the binaries together or set `XOVIUM_MESH_IMPORT` to the mesh importer. System Assimp, libpng, tinyxml2 and libarchive libraries remain required. Installed runtime commands do not invoke Python or the build scripts.

## 3. Use the editor

```bash
./run.sh
# Or open a vehicle/project immediately:
./run.sh /path/to/model.sdf
./run.sh /path/to/vehicle.xovmodel
```

1. Choose **New** or **Open model**. Existing Xovium projects are under `xovium/shared/models/cessna/model.xovmodel` and `xovium/shared/models/rover/model.xovmodel`; the original SDF sources remain in each vehicle’s `source` folder.
2. Add airspeed, GPS/GNSS, barometer, IMU, magnetometer, RGB camera, depth camera, LiDAR or contact sensors. Select the parent link in the inspector.
3. Use **Move** or **Rotate** handles in the viewport, or enter position and rotation values. Local/world handles and snapping are available. Camera frustums and the camera preview show the mounting direction.
4. Set sampling rate, topic and sensor-specific parameters. Add simulator plugin XML when the target simulator provides the corresponding plugin library.
5. **Save .xovmodel** packages the project and its resources. **Export** creates simulator assets in a new or empty directory and reports conversion limits.

Right-drag orbits the viewport, middle-drag pans, and the wheel zooms. **F** frames the model. **Ctrl+S** saves, **Ctrl+Z/Ctrl+Y** undo/redo, and **Delete** removes a selected sensor or plugin. The camera preview is a mounting preview, not simulated sensor output.

Coordinates use metres with **X forward, Y left, Z up**. The inspector displays degrees; stored rotations use roll, pitch and yaw in radians. Sensors remain attached to their chosen link.

### ArduPilot vehicle settings

Under **Scene → Vehicle settings**, enable **Configure ArduPilot** to set a MAVLink system ID (1–255) and select the IMU used by the Xovium ArduPilot Gazebo launcher. The selection follows the sensor ID across renames. Choose **Automatic** to use the first enabled IMU. Reselect the IMU before saving if you delete or disable an explicitly selected sensor.

These optional settings travel in the `ardupilot` object in `project.json`. Older projects default to system ID 1 and automatic IMU selection. The Xovium Installer supplies the Cessna and R1 actuator mappings. Native ArduPilot SITL uses its own sensors. A standalone Gazebo export still requires a flight controller bridge.

### Edit a world

Open **Worlds → Edit world** in the ArduPilot installer or start the editor directly.

```bash
./run.sh --world /path/to/shared/worlds/sitl/world.sdf
```

Edit the latitude, longitude, elevation and initial heading, or change Gazebo's maximum physics step and real-time factor. Drag a model origin in plan view or enter east, north, up and yaw in the inspector. The grid shows metres and the arrow shows the Xovium starting direction. Heading is clockwise from north in degrees. The `xovium_spawn` SDF frame stores yaw in radians from east. Native SITL reads the origin and heading. Gazebo also loads the edited scene and physics.

The editor handles one named SDF world. It shows directly placed models and footprints of aligned box visuals. Relative frames, includes, meshes and plugin definitions remain in the XML. The editor leaves poses with explicit frame or rotation attributes untouched. Use **Ctrl+Z**, **Ctrl+Y** and **Ctrl+S** to undo, redo and save. Save checks for external edits and replaces the source atomically. Keep a backup when editing external SDF files, since XML formatting may change.

For scripted changes, export the settings as JSON, edit that file, then write a new SDF beside the original to retain relative resource paths.

```bash
./run.sh --cli world world.sdf > settings.json
./run.sh --cli world world.sdf --settings settings.json --output edited.sdf
```

### Command line

```bash
./run.sh --cli new --workspace /tmp/my-vehicle --name MyVehicle --vehicle fixed-wing
./run.sh --cli import /path/to/model.sdf --workspace /tmp/imported-vehicle
./run.sh --cli validate --workspace /tmp/imported-vehicle
./run.sh --cli save --workspace /tmp/imported-vehicle --output /path/to/vehicle.xovmodel
./run.sh --cli export --workspace /tmp/imported-vehicle --target gazebo --output /path/to/empty-export
```

Targets are `gazebo`, `isaac`, `sih`, `unreal` and `flightgear`. Use `./run.sh --cli --help` for all options. Imported models and source files are read without modification. Save/export writes are transactional; an export refuses to overwrite a nonempty directory.

### Nominal camera profile

Use the model tool to compare an authored camera with a recorded RGB stream. The
`camera-profile` command reads an existing workspace and prints one JSON object
to standard output. For a portable bundle, import it into a fresh workspace first.

```bash
workspace=$(mktemp -d)
./run.sh --cli import /path/to/vehicle.xovmodel --workspace "$workspace"
./run.sh --cli camera-profile --workspace "$workspace" > camera-profile.json
```

In schema `xovium.camera.v1`, each entry in `cameras` describes an enabled RGB8
pinhole camera. Match recordings by the project's `sensor_id`. It survives renames
and bundle round trips. Importing the original SDF again generates new IDs.

- `width` and `height` are pixels. The tool computes horizontal `focal_px` as
  `width / (2 * tan(horizontal_fov_rad / 2))`. The requested rate is `rate_hz`.
- `pose.position_m` and `pose.rpy_rad` give the mount relative to `parent_link`.
  The FLU axes point forward, left and up. Roll, pitch and yaw use radians.
- `skipped` lists disabled cameras, depth cameras and incompatible SDF settings
  such as monochrome images, lens distortion and custom intrinsics. Read
  `warnings` for sensor types retained only in the source SDF. With no eligible
  cameras, `cameras` is empty.

The profile is nominal. It describes the editor settings before rendering.
Measure hardware calibration, actual frame timing and runtime mounting separately.
An invalid workspace, duplicate ID or missing image dimensions or field of view
produces `ok: false` and a nonzero exit status. The command leaves the project unchanged.

## Project format and interoperability

`.xovmodel` is a ZIP bundle containing versioned `project.json` and local assets. The document stores links, visuals, inertial properties, sensors, plugins and optional joints. Imported SDF is retained for dynamics and extension settings. The JSON schema is in [schema/model.schema.json](schema/model.schema.json).

Save edits directly to a model’s `.xovmodel` file in `xovium/shared/models`. Before each simulator starts, Xovium checks bundle, converter and adapter hashes and verifies generated files. Missing or outdated conversions are rebuilt for that simulator; unchanged outputs are reused. A conversion failure stops startup and leaves the previous model intact.

For a new vehicle, select its `.xovmodel` as the custom model in Xovium Installer and choose the Cessna or rover dynamics adapter. The installer stores it at `shared/models/custom/model.xovmodel`. Extra bundles placed under `shared/models` are also converted into the simulator model library; the installer’s shared model selection determines which vehicle launches. Gazebo uses native SDF definitions. Other simulators retain their chosen dynamics adapter, and Isaac cameras retain their edited mounting transforms; arbitrary sensor plugins still require runtime integration. Use each export report for sensor support and bridge routing requirements.

## Validation

CI builds both the desktop editor and headless C++ tools on Ubuntu 24.04, checks build-script syntax, and exercises native mesh import, validation, portable save/reopen and Gazebo export. Local validation also covers actual PX4 Cessna/rover imports, native SDF parsing, USD camera transforms, texture packaging and interactive viewport controls. Simulator runtime behavior requires testing in the corresponding simulator.

## Limitations

- Imported geometry alone does not define vehicle aerodynamics, actuators or a flight controller. New model exports need an appropriate dynamics/collision setup before simulation.
- PX4 Gazebo bridges expect specific sensor names, parent links and topics. Arbitrary sensor placement/naming requires matching bridge configuration.
- GPS, barometer, airspeed and other metadata-only exports need a runtime adapter in Isaac, Unreal or FlightGear. This editor does not modify installed simulator bridges.
- USD/native visual exports preserve static mounting hierarchy; they do not recreate arbitrary articulated dynamics. Unreal native packages require running the supplied importer in Unreal Editor. FlightGear exports require a separate aircraft/FDM setup.
- The viewport and visual converters use base-color textures. Other imported texture maps are retained in the project but are not fully recreated as simulator materials.
- Nested models, includes, unresolved external resources and unsupported SDF frame relationships are rejected instead of being silently flattened. Imported extension settings are retained where possible and listed in the export report.

## License

BSD 3-Clause. Copyright (c) 2026 Xovium Tech. See [LICENSE](LICENSE) and [third-party notices](THIRD_PARTY.md).
