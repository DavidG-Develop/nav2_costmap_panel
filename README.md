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

## Known limitations

- Integer editors use Qt's 32-bit `QSpinBox`; wider descriptor ranges are clamped.
- Array editing uses YAML list syntax in a line edit.
- An open dialog preserves staged edits when external parameter events arrive. Reopen it to load external values.
- Graph discovery is refreshed on demand rather than continuously monitored.
- Runtime behavior depends on each Nav2 node accepting dynamic parameter changes.
- Nav2 filter toggle services do not expose a corresponding state getter and do not update the `enabled` parameter. The panel tracks filter service calls made through the current panel instance, but cannot detect external filter toggle service calls.
- Discovery deliberately fetches only `plugins`, `filters`, and each instance's `plugin` and `enabled` values. Consequently, whole-costmap export currently contains this discovered plugin/filter configuration rather than every costmap-level parameter. Opening a settings dialog does not expand the whole-costmap export cache.
- Modified indicators currently compare the parameters loaded during lightweight discovery; they do not represent every recursively listed setting.
- Capability probing by writing current values is intentionally avoided: callbacks may have side effects and a successful ROS write does not prove that a plugin consumed the value.
