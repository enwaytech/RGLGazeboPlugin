# RGL Gazebo Plugin

---

<h1 align="center">
  <img src="docs/images/RGLGazeboPlugin_logo.png" width="60%" alt="RGL Gazebo Plugin Logo">
</h1>

---
# About the project

RGL Gazebo Plugin has been created by [Robotec.AI](https://robotec.ai/) to bring [Robotec GPU Lidar](https://github.com/RobotecAI/RobotecGPULidar) to [Gazebo](https://gazebosim.org/home).

Key features:
- Point cloud computation using hardware-accelerated raytracing (Nvidia OptiX)
- High performance (~4x improvement over `gpu_lidar` sensor from Gazebo)
- Multiple LiDAR pattern configuration methods, including importing a pattern from a binary file
- Realistic presets of the most popular LiDARs

## Requirements:

- OS: [Ubuntu 22.04](https://releases.ubuntu.com/jammy/) or [Ubuntu 24.04](https://releases.ubuntu.com/noble/)

- Gazebo: [Harmonic](https://gazebosim.org/docs/harmonic/install)

- GPU: CUDA-enabled

- CUDA Toolkit 11.7 or newer with `nvcc`, to build `RobotecGPULidar`

- Nvidia Driver: [See RGL requirements](https://github.com/RobotecAI/RobotecGPULidar/tree/v0.21.0#runtime-requirements)

## Installation:

### Using pre-built libraries
1. Download libraries from [release](https://github.com/RobotecAI/RGLGazeboPlugin/releases).
2. Make RGL plugins visible to Gazebo:
    - Move libraries to the plugin's directories.
      - If Gazebo installed from apt:
        ```shell
        cp libRobotecGPULidar.so /usr/lib/x86_64-linux-gnu/gz-sim-8/plugins
        cp libRGLServerPluginInstance.so /usr/lib/x86_64-linux-gnu/gz-sim-8/plugins
        cp libRGLServerPluginManager.so /usr/lib/x86_64-linux-gnu/gz-sim-8/plugins
        cp libRGLVisualize.so /usr/lib/x86_64-linux-gnu/gz-sim-8/plugins/gui
        ```
      - If Gazebo installed from the ROS repository ([see](https://gazebosim.org/docs/latest/ros_installation/#installing-the-default-gazebo-ros-pairing)):
        ```shell
        cp libRobotecGPULidar.so /opt/ros/${ROS_DISTRO}/opt/gz_sim_vendor/lib/gz-sim-8/plugins
        cp libRGLServerPluginInstance.so /opt/ros/${ROS_DISTRO}/opt/gz_sim_vendor/lib/gz-sim-8/plugins
        cp libRGLServerPluginManager.so /opt/ros/${ROS_DISTRO}/opt/gz_sim_vendor/lib/gz-sim-8/plugins
        cp libRGLVisualize.so /opt/ros/${ROS_DISTRO}/opt/gz_sim_vendor/lib/gz-sim-8/plugins/gui
        ```
    - Or set environment variables:
    ```shell
    # Assuming that system plugin libraries are located in RGLServerPlugin directory,
    # and gui plugins (libRGLVisualize.so) in RGLVisualize.
    export GZ_SIM_SYSTEM_PLUGIN_PATH=`pwd`/RGLServerPlugin:$GZ_SIM_SYSTEM_PLUGIN_PATH
    export GZ_GUI_PLUGIN_PATH=`pwd`/RGLVisualize:$GZ_GUI_PLUGIN_PATH
    ```
### Building from source

#### Docker
```shell
docker build \
   --target=exporter \
   --output=install .
```
*Note: Build with [ROS Jazzy](https://docs.ros.org/en/jazzy/index.html) using [colcon](https://colcon.readthedocs.io/en/released/)*

#### Manual
```shell
mkdir build && cd build
cmake .. && make -j && make install
cd ..
# Make it visible to Gazebo via environment variables:
export GZ_SIM_SYSTEM_PLUGIN_PATH=`pwd`/install/RGLServerPlugin:$GZ_SIM_SYSTEM_PLUGIN_PATH
export GZ_GUI_PLUGIN_PATH=`pwd`/install/RGLVisualize:$GZ_GUI_PLUGIN_PATH
```

#### Using custom build of RobotecGPULidar

By default, the `RGLGazebPlugin` downloads the `RobotecGPULidar` sources and the OptiX 7.2 headers and builds the library, which needs the CUDA compiler (`nvcc`). To use your own build of `RobotecGPULidar`, set the following CMake variables when configuring the project:
```shell
# RGL_CUSTOM_LIBRARY_PATH - Path to the custom RobotecGPULidar library build
# RGL_CUSTOM_API_HEADER_PATH - Path to the include directory with API headers compatible with the custom library build
#                              (`include` directory of `RobotecGPULidar` project)
# Example:
cmake \
  -DRGL_CUSTOM_LIBRARY_PATH="$HOME/RobotecGPULidar/build/lib/libRobotecGPULidar.so" \
  -DRGL_CUSTOM_API_HEADER_PATH="$HOME/RobotecGPULidar/include" \
  ..
```

## Demo:

![](docs/videos/prius.gif)

Launch the prepared simulation from `test_world` directory:
```shell
gz sim sonoma_with_rgl.sdf
```

1. Start the simulation by pressing play
2. The lidar hits should be visible in the GUI
3. You can control the car using the Teleop plugin (preferably changing the steering to the keyboard and upping the speed to 15)

The second sample world (rgl_playground.sdf) contains all supported object types with this plugin. Since the pattern_type is configured as `pattern_preset`, it is required to set `RGL_PATTERNS_DIR` environment variable before running the simulation:
```shell
# From the top-level directory of this repository
export RGL_PATTERNS_DIR=`pwd`/lidar_patterns
gz sim test_world/rgl_playground.sdf
```

## Using the plugin:

RGLServerPlugin contains two plugins: `RGLServerPluginManager` and `RGLServerPluginInstance`. For the plugin to work properly, we need to include both.

## How to include RGLServerPluginManager in your sdf:
```xml
<plugin name='rgl::RGLServerPluginManager' filename='RGLServerPluginManager'>
    <do_ignore_entities_in_lidar_link>true</do_ignore_entities_in_lidar_link>
</plugin>
```

### Parameters description:
- **do_ignore_entities_in_lidar_link** - if enabled, all entities attached to the same \<link\> as lidar will be ignored from raycasting. It could be useful when a visual representation of the sensor is added. (optional, default: true) \
*Note: It has been noticed that when the lidar link is chained to another link with a joint component, the entity tree is simplified and the parent link becomes the lidar link. In such case, the whole robot could be ignored from raycasting. Yet to be resolved.*

This is a global plugin and should be included only once per sdf, preferably inside the world entity. RGLServerPluginManager is responsible for synchronizing the scene between Gazebo and GPU (CUDA). At the moment manager handles all primitive geometry types (Box, Capsule, Cylinder, Ellipsoid, Sphere), planes, meshes and submeshes.

![](docs/images/RGLServerPluginManager.png)

## How to include RGLServerPluginInstance in your sdf:
Inside the link entity in your model, add a custom sensor:
```xml
<sensor name="UniqueSensorName" type="custom">
  <plugin filename="RGLServerPluginInstance" name="rgl::RGLServerPluginInstance">
    <range>
        <min>0</min>
        <max>100</max>
    </range>
    <update_rate>10</update_rate>
    <update_on_paused_sim>false</update_on_paused_sim>
    <topic>rgl_lidar</topic>
    <frame>RGLLidar</frame>
    <pattern_preset>Alpha Prime</pattern_preset>
  </plugin>
</sensor>
```

### Parameters description:
- **range** - the minimum and maximum range that the hits will be registered (in meters).

- **update_rate** - the frequency at which the lidar will perform raycasting (in Hz).

-  **topic** - topic on which pointcloud message (gz::msgs::PointCloudPacked) will be published. A second topic with the `/world` postfix will also be created for visualization purposes.

- **frame** - frame_id for point cloud message header.

- **update_on_paused_sim** - determines whether the lidar is active when the simulation is paused (optional, default: false).

- **pattern_\<type\>** - definition of the lidar firing pattern. Each type has different parameters described below.

- **noise** - Gaussian noise added to the measurements (optional, see [RGL docs](https://github.com/RobotecAI/RobotecGPULidar/blob/main/docs/GaussianNoise.md)). Each child is optional; inside a child `stddev` is required, `mean` and `stddev_rise_per_meter` default to 0 and `axis` defaults to `z`. A child with all values zero is skipped.
  ```xml
  <noise>
    <distance>                    <!-- meters, along the ray -->
      <mean>0.0</mean>
      <stddev>0.01</stddev>
      <stddev_rise_per_meter>0.0</stddev_rise_per_meter>  <!-- distance only -->
    </distance>
    <angular_hitpoint>            <!-- radians, rotates hit points around the lidar origin -->
      <stddev>0.001</stddev>
      <axis>z</axis>              <!-- angular only: x, y or z in lidar frame -->
    </angular_hitpoint>
    <angular_ray>                 <!-- radians, rotates rays before raytracing; same parameters as angular_hitpoint -->
      <stddev>0.001</stddev>
    </angular_ray>
  </noise>
  ```

- **extended_output** - adds per-point fields to the published point cloud (optional, default: false). The first four fields are unchanged; the `/world` topic uses the same layout. Not supported for `pattern_lidar2d` (ignored with a warning).

  | field | offset | type | meaning |
  |---|---|---|---|
  | `x`, `y`, `z` | 0, 4, 8 | FLOAT32 | hit point (meters) |
  | `intensity` | 12 | FLOAT32 | `laser_retro` of the hit visual |
  | `ray_index` | 16 | UINT32 | index of the ray in the pattern (`ring * horizontal_samples + column` for `pattern_uniform`; for alternating patterns the index in the whole pattern file) |
  | `incident_angle` | 20 | FLOAT32 | angle between the ray and the surface normal, radians in [0, pi/2] |
  | `is_reflected` | 24 | UINT8 | 1 if the point is a mirror reflection (see `specular_laser_retro`), else 0 |

  `point_step` is 28 (3 padding bytes keep the fields 4-byte aligned). With `noise`, `ray_index` and `incident_angle` describe the ray and the surface hit before noise is applied.
  ```xml
  <extended_output>true</extended_output>
  ```

- **specular_laser_retro** - enables single-bounce mirror reflections (optional, default: no reflections). Visuals whose `<laser_retro>` equals this value are mirrors. A ray hitting a mirror is reflected (`d' = d - 2 (d.n) n`) and traced again from the hit point with the remaining range (total path limited to `range/max`):
  - the reflected ray hits a surface: the point is reported along the original ray at the total path length (where a time-of-flight sensor sees it), with `intensity` = `laser_retro` and `incident_angle` of the reflected surface and `is_reflected` = 1;
  - the reflected ray hits nothing or another mirror: the point stays on the mirror surface with `intensity` = the specular value and `is_reflected` = 0.

  Can be used without `extended_output` (basic point cloud layout). Cannot be combined with `noise` (the plugin is disabled with an error). Not supported for `pattern_lidar2d` (ignored with a warning). Mark mirrors with a value no regular visual uses, e.g. -1:
  ```xml
  <specular_laser_retro>-1.0</specular_laser_retro>
  <!-- in the mirror model -->
  <visual name="mirror">
    <laser_retro>-1</laser_retro>
    ...
  </visual>
  ```
  See `test_world/rgl_mirror.sdf` for an example.

### Pattern types:

- **pattern_uniform**\
  An analog to the gpu_lidar configuration (angles in radians).
  ```xml
  <pattern_uniform>
      <horizontal>
          <samples>1800</samples>
          <min_angle>-3.14159</min_angle>
          <max_angle>3.14159</max_angle>
      </horizontal>
      <vertical>
          <samples>128</samples>
          <min_angle>-0.436332</min_angle>
          <max_angle>0.261799</max_angle>
      </vertical>
  </pattern_uniform>
  ```

- **pattern_custom**\
  **channels** attribute defines the angular position of lidar channels (angles in radians). Horizontal samples are uniformly distributed.
  ```xml
  <pattern_custom channels="0.69 -0.69 0.26 -0.26">
      <horizontal>
          <samples>3600</samples>
          <min_angle>-3.14159</min_angle>
          <max_angle>3.14159</max_angle>
      </horizontal>
  </pattern_custom>
  ```

- **pattern_preset**\
  We have prepared several lidar presets. You can type in the name of a LiDAR to use its pattern (all available patterns are shown below).\
  *Note: All presets are assumed to work at 10Hz update rate*
  ```xml
  <pattern_preset>Alpha Prime</pattern_preset>
  <pattern_preset>Puck</pattern_preset>
  <pattern_preset>Ultra Puck</pattern_preset>
  <pattern_preset>OS1 64</pattern_preset>
  <pattern_preset>Pandar64</pattern_preset>
  <pattern_preset>Pandar40P</pattern_preset>
  <pattern_preset>Livox Avia</pattern_preset>
  <pattern_preset>Livox Horizon</pattern_preset>
  <pattern_preset>Livox Mid40</pattern_preset>
  <pattern_preset>Livox Mid70</pattern_preset>
  <pattern_preset>Livox Mid360</pattern_preset>
  <pattern_preset>Livox Tele15</pattern_preset>
  ```
  **Note:** Before launching the simulation it is required to set `RGL_PATTERNS_DIR` environment variable with the path to pattern presets directory (`lidar_patterns` from repository).
  ```shell
  # For example
  export RGL_PATTERNS_DIR=`pwd`/lidar_patterns
  ```

- **pattern_preset_path**\
  If you wish so, You can create your own preset by providing a binary file with the structure below repeated as many times as you fancy. Please note that an absolute path is required.
  ```c
  /**
   * Row-major matrix with 3 rows and 4 columns of 32-bit floats.
   */
  typedef struct
  {
  	float value[3][4];
  } rgl_mat3x4f;
  ```
  <div style="text-align:center"><img src=docs/images/Mat3x4f.png width=200/></div>

  ```xml
  <pattern_preset_path>/home/some1/your-preset.mat3x4f</pattern_preset_path>
  ```

- **pattern_lidar2d**\
  Almost the same as `pattern_uniform` but only has
  the `horizontal` element and publishes a
  `LaserScan` message instead of a point cloud
  ```xml
  <pattern_lidar2d>
      <horizontal>
          <samples>1800</samples>
          <min_angle>-3.14159</min_angle>
          <max_angle>3.14159</max_angle>
      </horizontal>
  </pattern_lidar2d>
  ```

## How to visualize in Gazebo
To enable non-uniform point clouds visualization in Gazebo Fortress that are produced by `RGLServerPlugin`, we port [PointCloud gui plugin](https://github.com/gazebosim/gz-gui/tree/gz-gui7/src/plugins/point_cloud) from Gazebo Garden and create `RGLVisualize`. It reimplements the minimal functionality of receiving PointCloudPacked messages (in a world coordinate frame) and rendering them in the scene.

After starting the simulation:
1. Add `RGLVisualize` gui plugin.
2. Select topic with `/world` postfix.

## Level of detail
At [Robotec.AI](https://robotec.ai/) we care about every little detail of our product, so our presets mimic the patterns exactly. We take into account the fact that in many lidars, the lasers are staggered (not positioned exactly one above another), like in the Ultra Puck according to the [manual, page 118](https://icave2.cse.buffalo.edu/resources/sensor-modeling/VLP32CManual.pdf).

| **Ultra Puck one horizontal step pattern** | **RGL digital twin** |
|---|---|
| ![](docs/images/UltraPuck_pattern.png) | ![](docs/images/UltraPuck_rgl_pattern.png) |

## Ray pattern comparison
| **RGL uniform pattern** | **gpu_lidar uniform pattern** |
|---|---|
| ![](docs/images/RGL_uniform.png) | ![](docs/images/GPU_lidar_uniform.png) |

## Acknowledgements

The project benefited from significant contributions and support of [Dexory](https://www.dexory.com/).
Features such as LaserScan publishing and Laser Retro as well as update to the newest RGL version were possible thanks to their dedication to the open source community.
