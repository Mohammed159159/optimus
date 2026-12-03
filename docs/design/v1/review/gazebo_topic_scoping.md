Searched "ignition-gazebo-diff-drive-system" "odom_topic" "topic" "tf_topic" URDF gazebo
Searched "ignition-gazebo-odometry-publisher-system" "odom_topic" URDF gazebo

You resolve this by explicitly declaring flat, unscoped topic names inside your URDF `<gazebo>` blocks (so Ignition/Gazebo Fortress doesn't auto-generate `/model/<name>/...` or `/world/<w>/...` paths), **or** by mapping the scoped Gazebo names to clean ROS 2 names in your `ros_gz_bridge` YAML.

Declaring them explicitly in URDF is cleaner because your `bridge_config.yaml` stays 1:1 and never breaks if you rename the robot or world.

### 1. Explicit `<topic>` Tags in URDF (Recommended)

#### `DiffDrive` plugin
Use `<topic>`, `<odom_topic>`, and `<tf_topic>` (note: `<tf_topic>` can be set to an unused Gazebo topic or omitted from the bridge so `ekf_node` stays the sole `odom -> base_footprint` publisher):

```xml
<gazebo>
  <plugin filename="ignition-gazebo-diff-drive-system"
          name="ignition::gazebo::systems::DiffDrive">
    <left_joint>left_wheel_joint</left_joint>
    <right_joint>right_wheel_joint</right_joint>
    <wheel_separation>0.175</wheel_separation>
    <wheel_radius>0.035</wheel_radius>

    <!-- Explicit unscoped Gazebo topics -->
    <topic>/cmd_vel</topic>
    <odom_topic>/wheel/odom</odom_topic>
    <tf_topic>/gazebo/unused_tf</tf_topic>

    <frame_id>odom</frame_id>
    <child_frame_id>base_footprint</child_frame_id>
    <odom_publish_frequency>50</odom_publish_frequency>
  </plugin>
</gazebo>
```

#### `OdometryPublisher` plugin (Ground-Truth Eval Only)
```xml
<gazebo>
  <plugin filename="ignition-gazebo-odometry-publisher-system"
          name="ignition::gazebo::systems::OdometryPublisher">
    <odom_frame>odom</odom_frame>
    <robot_base_frame>base_footprint</robot_base_frame>
    <odom_topic>/ground_truth/odom</odom_topic>
    <tf_topic>/gazebo/unused_gt_tf</tf_topic>
    <dimensions>2</dimensions>
    <odom_publish_frequency>50</odom_publish_frequency>
  </plugin>
</gazebo>
```

#### Sensors (`camera`, `imu`, `gpu_lidar`)
Add `<topic>` inside each `<sensor>` block (plus `<ignition_frame_id>` so headers match your URDF frames):

```xml
<gazebo reference="camera_link">
  <sensor name="front_camera" type="camera">
    <always_on>true</always_on>
    <update_rate>30</update_rate>
    <topic>/camera/image_raw</topic>
    <ignition_frame_id>camera_optical_frame</ignition_frame_id>
    <camera>
      <camera_info_topic>/camera/camera_info</camera_info_topic>
      <!-- ... -->
    </camera>
  </sensor>
</gazebo>

<gazebo reference="imu_link">
  <sensor name="imu" type="imu">
    <always_on>true</always_on>
    <update_rate>100</update_rate>
    <topic>/imu/data</topic>
    <ignition_frame_id>imu_link</ignition_frame_id>
    <!-- ... -->
  </sensor>
</gazebo>

<gazebo reference="lidar_link">
  <sensor name="lidar" type="gpu_lidar">
    <always_on>true</always_on>
    <update_rate>15</update_rate>
    <topic>/scan</topic>
    <ignition_frame_id>lidar_link</ignition_frame_id>
    <!-- ... -->
  </sensor>
</gazebo>
```

---

### 2. Alternative: Remap in `ros_gz_bridge` YAML (No URDF Changes)
If you ever use a third-party URDF you can't edit, map the scoped `gz_topic_name` to a clean `ros_topic_name` in `bridge_config.yaml`:

```yaml
- ros_topic_name: "/cmd_vel"
  gz_topic_name: "/model/optimus/cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"
  gz_type_name: "ignition.msgs.Twist"
  direction: ROS_TO_GZ
```

### Quick Verification Step
After spawning in Gazebo Fortress, run `ign topic -l` (or `gz topic -l`) to confirm the exact active transport topic names before starting `ros_gz_bridge`.
