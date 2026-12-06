# nav2_costmap_panel

An RViz2 panel for inspecting and configuring Nav2 costmap layers and filters, and editing filter masks. Plugin parameters are discovered at runtime, including parameters from custom plugins.

<img src="imgs/panel.png" alt="Costmap panel" width="40%">
<img src="imgs/config.png" alt="Parameter editor" width="80%">

## Distribution support

| ROS 2 distribution | Status |
| --- | --- |
| Jazzy | [![Jazzy](https://github.com/DavidG-Develop/nav2_costmap_panel/actions/workflows/ros2-status-jazzy.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_costmap_panel/actions/workflows/ros2-status-jazzy.yaml) |
| Lyrical | [![Lyrical](https://github.com/DavidG-Develop/nav2_costmap_panel/actions/workflows/ros2-status-lyrical.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_costmap_panel/actions/workflows/ros2-status-lyrical.yaml) |
| Rolling | [![Rolling](https://github.com/DavidG-Develop/nav2_costmap_panel/actions/workflows/ros2-status-rolling.yaml/badge.svg?branch=main)](https://github.com/DavidG-Develop/nav2_costmap_panel/actions/workflows/ros2-status-rolling.yaml) |

## Installation

In a ROS 2 workspace containing this package, select your installed distribution and build:

```bash
export ROS_DISTRO=jazzy  # or lyrical or rolling
source /opt/ros/${ROS_DISTRO}/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro "${ROS_DISTRO}"
colcon build --packages-select nav2_costmap_panel --symlink-install
source install/setup.bash
```

`nav2_msgs` must be installed in the RViz environment. The build uses the Qt version provided by RViz.

## Usage

Start RViz with the panel already open:

```bash
ros2 launch nav2_costmap_panel costmap_panel.launch.py
```

For simulation, add `use_sim_time:=true`. To load your own RViz configuration, add `rviz_config:=/path/to/config.rviz`.

Select a namespace and refresh to discover its global and local costmap layers and filters. Root (`/`) and nested robot namespaces are supported. The supplied Map display uses `/map`; select your robot's map topic and fixed frame in RViz when needed. To add the panel to an existing RViz session, choose **Panels → Add New Panel → nav2_costmap_panel/CostmapPanel**.

Click a layer to change its `enabled` parameter. Standard filter cards use the filter's `toggle_filter` service. The settings button opens a searchable, generic parameter editor; edits are staged until **Apply**, and read-only descriptors are respected. Whether a parameter affects a running plugin depends on Nav2 and the plugin's dynamic parameter support.

The **Export** menu saves a layer, filter, or costmap configuration as YAML. Whole-costmap exports currently contain the discovered plugin and filter configuration, not every costmap-level parameter.

## Filter masks

Open **Mask** on a filter card to load its raster mask and display the navigation map underneath. Choose **Polygon** to draw a new region, finish it, and click **Paint selection** or **Apply**. Use **Select region** to edit or erase an existing region; brush and eraser modes are also available. Existing raster boundaries are approximated as polygons at cell resolution.

Persistent **Apply** requires a running Nav2 `map_saver_server` with write access to the mask files in the Nav2 environment. The panel sends the edited mask to MapSaver in raw mode, then calls the mask server's `load_map` service. Review the selected saver and Nav2-side YAML path before applying. MapSaver does not create backups or save atomically; keep a backup of important masks. An RViz session publisher is also available for temporary changes, and **Export mask** saves a local YAML and PGM copy.

The map and mask must use the same frame. The editor modifies masks for already configured filters; it does not add filter plugins to Nav2.
