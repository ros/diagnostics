General information about this repository, including legal information and known issues/limitations, is given in [README.md](../README.md) in the repository root.

# The diagnostic_aggregator package

The `aggregator_node` receives [`diagnostic_msgs/msg/DiagnosticArray`](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticArray.html)
messages on `/diagnostics`, categorizes them using analyzer plugins, and publishes the results on `/diagnostics_agg`.
The analyzers prepend paths to the diagnostic status names, so tools such as [rqt_robot_monitor](https://index.ros.org/p/rqt_robot_monitor) can display them in a hierarchy.

## Example

Consider a robot with two arms, two legs, and four cameras. Its diagnostic sources include:

```text
/arms/left/motor
/arms/right/motor
/legs/left/motor
/legs/right/motor
/sensors/left/cam
/sensors/right/cam
/sensors/front/cam
/sensors/rear/cam
```

We want to group the diagnostics by body part, all sensors, all motors, and the left and right sides of the robot.
The [example_analyzers.yaml](example/example_analyzers.yaml) configuration does this using several analyzers and a nested `AnalyzerGroup`:

```yaml
analyzers:
  ros__parameters:
    path: Aggregation
    arms:
      type: diagnostic_aggregator/GenericAnalyzer
      path: Arms
      startswith: [ '/arms' ]
    legs:
      type: diagnostic_aggregator/GenericAnalyzer
      path: Legs
      startswith: [ '/legs' ]
    sensors:
      type: diagnostic_aggregator/GenericAnalyzer
      path: Sensors
      startswith: [ '/sensors' ]
    motors:
      type: diagnostic_aggregator/GenericAnalyzer
      path: Motors
      contains: [ '/motor' ]
    topology:
      type: diagnostic_aggregator/AnalyzerGroup
      path: Topology
      analyzers:
        left:
          type: diagnostic_aggregator/GenericAnalyzer
          path: Left
          contains: [ '/left' ]
        right:
          type: diagnostic_aggregator/GenericAnalyzer
          path: Right
          contains: [ '/right' ]
```

Run the complete example, including a dummy diagnostics publisher and an analyzer added at runtime:

```bash
ros2 launch diagnostic_aggregator example.launch.py
```

See the [example README](example/README.md) for details.
`rqt_robot_monitor` displays the status of each group and its children, allowing you to see which part of the robot has a problem:

![Example diagnostics hierarchy in rqt_robot_monitor](doc/rqt_robot_monitor.png)

## Configuration and launching

The `aggregator_node` executable uses the node name `analyzers` by default.
In a ROS 2 YAML parameter file, put the node's parameters below `ros__parameters`, with each analyzer under its own unique key.
For example, save the following as `my_analyzers.yaml`:

```yaml
analyzers:
  ros__parameters:
    pub_rate: 1.0
    path: My Robot
    motors:
      type: diagnostic_aggregator/GenericAnalyzer
      path: Motors
      contains: [ 'Motor' ]
    joints:
      type: diagnostic_aggregator/GenericAnalyzer
      path: Joints
      regex: [ 'Joint.*' ]
```

`path` sets the common prefix for the output status names. The `type` of each analyzer is the plugin name exported by its package.
Additional parameters depend on the analyzer type.
Matching is performed on the diagnostic status name; more than one analyzer can match the same status.
Unmatched statuses are collected by the built-in `Other` analyzer and removed after five seconds without an update.

Launch the aggregator with the configuration file:

```bash
ros2 run diagnostic_aggregator aggregator_node --ros-args --params-file my_analyzers.yaml
```

In a ROS 2 Python launch file, configure the same executable with `launch_ros.actions.Node`:

```python
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='diagnostic_aggregator',
            executable='aggregator_node',
            output='screen',
            parameters=['/path/to/my_analyzers.yaml'],
        ),
    ])
```

If you change the node name or namespace, the YAML node selector must match it (or use an appropriate wildcard).

### Adding analyzers at runtime

The `add_analyzer` executable adds analyzer parameters to the running aggregator via `/analyzers/set_parameters_atomically`.
For example, save the following as `additional_analyzers.yaml`:

```yaml
/**:
  ros__parameters:
    optional:
      type: diagnostic_aggregator/GenericAnalyzer
      path: Optional
      contains: [ '/optional' ]
```

```bash
ros2 run diagnostic_aggregator add_analyzer --ros-args --params-file additional_analyzers.yaml
```

The aggregator reloads its analyzers on the next publish cycle when a new parameter is introduced.
In the example, this moves the `/optional/runtime/analyzer` diagnostic from `Other` into the `Optional` group.
See [example.launch.py.in](example/example.launch.py.in) and [example_add_analyzers.yaml](example/example_add_analyzers.yaml) for launching the additional analyzer alongside the aggregator.

## Analyzer plugins

The `aggregator_node` loads analyzer plugins that inherit from [`diagnostic_aggregator::Analyzer`](include/diagnostic_aggregator/analyzer.hpp).
The analyzer interface includes:

- `init()` - Initialize the analyzer with the base path, parameter namespace and ROS node.
- `match()` - Indicate whether the analyzer is interested in a diagnostic status name.
- `analyze()` - Process a matching status and indicate whether it was analyzed.
- `report()` - Return the processed diagnostic statuses.
- `getPath()` - Return the path used for the analyzer's output.
- `getName()` - Return the analyzer's display name.

Analyzers can implement their own evaluation of the input statuses. They are responsible for assigning diagnostic levels and names in their output.
For custom analyzers, build a package that depends directly on `pluginlib` and `diagnostic_aggregator`, implement the interface, and export the plugin with `pluginlib`.
See the [plugin description](plugin_description.xml) and the existing implementations for examples.

### GenericAnalyzer

[`diagnostic_aggregator/GenericAnalyzer`](include/diagnostic_aggregator/generic_analyzer.hpp) groups diagnostics by their status names and tracks stale items.
Its configuration supports the following options:

- `path` (string) - Name of the group, appended to the parent path.
- `startswith`, `contains`, `regex` (string arrays) - Match a name by prefix, substring or regular expression, respectively. Regular expressions must match the entire name.
- `remove_prefix` (string array) - Remove specified prefixes from the names of reported statuses.
- `find_and_remove_prefix` (string array) - Match by prefix and remove the same prefix from the reported names.
- `expected` (string array) - Prepopulate the analyzer with expected status names; combine this with a matching rule for the incoming statuses.
- `timeout` (double, default `5.0`) - Seconds without an update before an item is stale. A non-positive value disables this timeout.
- `discard_stale` (bool, default `false`) - Remove timed-out items instead of reporting them as stale.
- `num_items` (integer, default `-1`) - Expected number of items, with an error reported when a positive expected count differs from the observed count.

### AnalyzerGroup

[`diagnostic_aggregator/AnalyzerGroup`](include/diagnostic_aggregator/analyzer_group.hpp) groups other analyzers, including nested groups.
Use `path` to give the group a name, and put the child analyzers under `analyzers`, as shown by `topology` in the [example](#example).
Children are configured using the same parameters as top-level analyzers.

### DiscardAnalyzer

[`diagnostic_aggregator/DiscardAnalyzer`](include/diagnostic_aggregator/discard_analyzer.hpp) matches statuses using the `GenericAnalyzer` matching rules and discards the matched statuses.
Use it to exclude diagnostics from the aggregated output.

### IgnoreAnalyzer

[`diagnostic_aggregator/IgnoreAnalyzer`](include/diagnostic_aggregator/ignore_analyzer.hpp) ignores the parameters in its namespace and matches no statuses.
Its differences from `DiscardAnalyzer` matter when configuring a robot variant: statuses that are not matched by another analyzer still appear in `Other`, while statuses consumed by a `DiscardAnalyzer` are discarded.

## ROS API

### `aggregator_node`

#### Subscribed topics

- `/diagnostics` ([diagnostic_msgs/msg/DiagnosticArray](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticArray.html)) - Raw diagnostics input.

#### Published topics

- `/diagnostics_agg` ([diagnostic_msgs/msg/DiagnosticArray](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticArray.html)) - Aggregated diagnostics.
- `/diagnostics_toplevel_state` ([diagnostic_msgs/msg/DiagnosticStatus](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticStatus.html)) - Overall diagnostic level. `ERROR` and `WARN` take precedence over `STALE`; if no non-OK, non-stale status exists, stale or absent data yields `STALE`.

#### Parameters

- `pub_rate` (double, default `1.0`) - Aggregated diagnostics publication rate in Hz.
- `path` (string, default `""`) - Prefix for all aggregated status names.
- `other_as_errors` (bool, default `false`) - Treat unmatched diagnostic statuses as errors.
- `history_depth` (integer, default `1000`) - Keep-last history depth for the `/diagnostics` subscription.
- `critical` (bool, default `false`) - Publish immediately when an incoming diagnostic level exceeds the last published top-level level.
- `publish_values` (bool, default `true`) - Include key-value data in the aggregated `DiagnosticArray`; disabling it reduces message size.
- Analyzer-specific parameter namespaces, as described in [Configuration and launching](#configuration-and-launching).

## Testing and troubleshooting

If an analyzer fails to load or initialize, inspect the aggregator's ROS log messages.
Verify that the parameter file uses the correct node selector, provides `type` and `path` for each analyzer, and refers to plugins exported by installed packages.
Use the `ros2 run` command in [Configuration and launching](#configuration-and-launching) to reproduce an initialization failure independently of the robot's launch file.

With the appropriate workspace sourced, inspect the parameters and output:

```bash
ros2 param list /analyzers
ros2 topic echo /diagnostics_agg
```

For developers, the ROS 2 analyzer loading, matching and aggregation tests are in [test/](test/).
From the workspace containing the source package, run:

```bash
colcon test --packages-select diagnostic_aggregator
colcon test-result --verbose
```

Additional ROS 2 tutorials are welcome. Historical ROS 1 documentation is available on the [noetic-devel branch](https://github.com/ros/diagnostics/tree/noetic-devel/diagnostic_aggregator).
