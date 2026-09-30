# nav2_costmap_panel

An RViz2 panel for discovering, inspecting, editing, enabling/disabling, and exporting Nav2 costmap layers and filters at runtime. Plugin schemas are discovered through standard ROS 2 parameter services; no Nav2 layer type or parameter list is hardcoded.

**Panel**

<img src="imgs/panel.png" alt="Panel" width="40%">

**Config pop-up**

<img src="imgs/config.png" alt="Config pop-up" width="80%">

## Supported platforms

- ROS 2 Jazzy and Rolling
- Nav2 costmaps using the standard `plugins` and `filters` parameters
- RViz2, C++17, and the Qt major version used by RViz (Qt 5 on Jazzy and Qt 6 on current Rolling)

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd /root/ros2_ws
rosdep install --from-paths src/nav2_costmap_panel --ignore-src -r -y
colcon build --packages-select nav2_costmap_panel --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test --packages-select nav2_costmap_panel
colcon test-result --verbose
```

## Usage

Start RViz2, select **Panels → Add New Panel**, and choose `nav2_costmap_panel/CostmapPanel`. Enter a robot namespace and press **Refresh**. Costmap nodes detected in the ROS graph are also offered in the editable namespace selector.

The panel resolves `local_costmap/local_costmap` and `global_costmap/global_costmap`. Empty input and `/` mean the root namespace; `robot1`, `/robot1`, and nested names such as `/fleet/robot1` are normalized. One costmap may remain usable when the other is absent. If `/` is selected, neither root costmap exists, and graph discovery found a namespaced costmap, the first discovered namespace is selected and refreshed automatically.

Click a layer card body to update `<instance>.enabled`. Standard Nav2 filter cards instead call the namespaced `<instance>/toggle_filter` `std_srvs/srv/SetBool` service because changing a filter's `enabled` parameter does not change its runtime state. Service requests are asynchronous and failures are displayed.

The settings button reloads every recursively listed parameter below that instance, uses descriptors for documentation/ranges/read-only state, and stages edits until **Apply**. Parameters are shown in expandable prefix groups such as `General`, `scan`, and `scan2`; only `General` starts expanded. The dialog includes substring search plus **Expand all** and **Collapse all** controls. Only changed values are sent and individual rejection reasons are displayed. External parameter events refresh cards, and reopening a dialog reloads authoritative values without overwriting staged edits in an already-open dialog.

The editor is intentionally generic and does not contain plugin-specific mutability tables. Parameters are locked only when their ROS descriptor marks them read-only. All other parameters remain editable because ROS 2 does not advertise whether a plugin consumes a value dynamically; the running plugin's service result and logs remain authoritative. Standard Nav2 costmap filter configuration parameters are generally consumed during initialization rather than dynamically.

The Export menu writes the selected plugin, local costmap, global costmap, or both costmaps as YAML. Whole-costmap exports use the conventional `local_costmap.local_costmap.ros__parameters` and `global_costmap.global_costmap.ros__parameters` nesting.

## Interactive filter-mask editor

Use **Edit filter mask** or the **Mask** button on a filter card. The editor runs
inside RViz using its existing ROS node; no additional node or process is needed.
The required `nav2_msgs` dependency enables the filter's `filter_info_topic` to supply the mask
topic and encoding. Manual topic selection and offline map import are also supported.

`nav2_msgs` must be installed in the RViz/build container, not only in the
navigation container. CMake fails if it is missing rather than building a reduced
editor. Binary installations can use `sudo apt install ros-$ROS_DISTRO-nav2-msgs`.

- Load an existing `OccupancyGrid` mask or open a standard grayscale map YAML.
  **New from map** copies map geometry and creates an empty mask.
- Load the navigation map as a background using the **Map** topic field (defaults
  to the robot's namespaced `map`). Origins, resolutions and planar rotation are
  aligned when map and mask share a frame; mismatched frames are explicitly rejected.
- Existing nonzero raster regions are outlined automatically. **Select region**
  selects their polygon boundaries and switches to vertex editing. Drag vertices,
  then paint/apply to reshape; use Select region again to select another zone.
- Draw new polygons in the embedded canvas using **Polygon** mode.
  Click to add vertices; Enter or right-click finishes; Escape cancels.
- Select a connected raster region to recolor, reshape its boundary, or delete it.
  Editing preserves unrelated cells; existing raster masks do not require original
  polygon metadata. Brush/eraser modes and undo/redo support direct cell editing.
- Choose raw cell values or speed encoding. Filter and info-server parameters use
  the existing generic parameter dialog; changing painting coefficients alone
  does not reconfigure the running info server.
- **Export** saves lossless raw PGM plus map YAML. **Apply** keeps the dialog open.
  Persistent **Apply requires a running Nav2 MapSaver** (`map_saver_server`)
  in the Nav2 filesystem environment. The editor discovers `SaveMap` services
  and reads the mask server's `yaml_filename`. Review/select the saver service
  and the labeled Nav2-side YAML path; **Find server** refreshes discovery.
  RViz publishes the edited raster on a dedicated upload topic, asks MapSaver to
  overwrite the original basename in **raw PGM** mode, then calls the mask
  server's `load_map`. No RViz-side writable mount or Save As dialog is needed.
  MapSaver and the mask server must both see the same target path; merely running
  a saver on the RViz machine is not sufficient. Namespaced services are supported.
  The target must be an absolute `.yaml` path; `yaml_filename` is the startup
  path and may differ from a file loaded externally afterwards.
  Save/reload results and returned cells/geometry are checked before committing
  edits. Standard MapSaver offers no backups or atomic file transaction: failures
  may leave partial files, and a failed reload does not undo a completed save.
  Keep independent backups. Timeouts do not cancel a remote file write.
  **Export** remains a separate local Save As action.
- Alternatively publish from RViz with transient-local durability. This lasts
  only while the panel/RViz remains alive. Publishing alongside another source
  requires explicit confirmation because competing publishers can overwrite edits.

External mask updates do not silently overwrite staged changes. This editor changes
masks for already configured filters; adding/removing costmap plugin instances still
requires Nav2 configuration/lifecycle management. Keepout, speed, binary and zone
filters interpret raster values differently: use the configured filter's encoding,
and configure any zone state/parameter mappings separately. Raster boundaries are
cell-resolution approximations, not an original vector database.

Live Apply rejects rotated mask origins because standard Nav2 filters do not account
for mask rotation. Offline export preserves planar yaw but cannot represent nonzero
origin height. Colored map images are rejected to avoid ambiguous conversions;
import the live raster or use grayscale images. Large masks are limited to 16 million
cells. Very complex regions may be recolored/deleted even when boundary editing is
too large. Preview displays are temporary and are not saved in RViz configuration.

Tests cover geometry, raster editing, map round trips and Qt interactions.
DDS integration tests additionally exercise publishing and external
updates. They require permitted local UDP sockets. In restricted build environments
use `-DNAV2_COSTMAP_PANEL_TEST_DDS=OFF` to compile but not execute those tests;
this is not a substitute for testing in the target ROS environment.

## Other known limitations

- Integer editors use Qt's 32-bit `QSpinBox`; wider descriptor ranges are clamped.
- Array editing uses YAML list syntax in a line edit.
- An open dialog preserves staged edits when external parameter events arrive. Reopen it to load external values.
- Graph discovery is refreshed on demand rather than continuously monitored.
- Runtime behavior depends on each Nav2 node accepting dynamic parameter changes.
- Nav2 filter toggle services do not expose a corresponding state getter and do not update the `enabled` parameter. The panel tracks filter service calls made through the current panel instance, but cannot detect external filter toggle service calls.
- Discovery deliberately fetches only `plugins`, `filters`, and each instance's `plugin` and `enabled` values. Consequently, whole-costmap export currently contains this discovered plugin/filter configuration rather than every costmap-level parameter. Opening a settings dialog does not expand the whole-costmap export cache.
- Modified indicators currently compare the parameters loaded during lightweight discovery; they do not represent every recursively listed setting.
- Capability probing by writing current values is intentionally avoided: callbacks may have side effects and a successful ROS write does not prove that a plugin consumed the value.
