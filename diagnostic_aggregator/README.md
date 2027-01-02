General information about this repository, including legal information and known issues/limitations, are given in [README.md](../README.md) in the repository root.

# The diagnostic_aggregator package

This package contains the `aggregator_node`.
It listens to the [`diagnostic_msgs/DiagnosticArray`](https://index.ros.org/p/diagnostic_msgs) messages on the `/diagnostics` topic and aggregates and published them on the `/diagnostics_agg` topic.

One use case for this package is to aggregate the diagnostics of a robot.
Aggregation means that the diagnostics of the robot are grouped by various aspects, like their location on the robot, their type, etc.
This will allow you to easily see which part of the robot is causing problems.

## Example

In our example, we are looking at a robot with arms and legs.
The robot has two of each, one on each side.
The robot also 4 camera sensors, one left and one right and one in the front and one in the back.
These are all the available diagnostic sources:

```
/arms/left/motor
/arms/right/motor
/legs/left/motor
/legs/right/motor
/sensors/left/cam
/sensors/right/cam
/sensors/front/cam
/sensors/rear/cam
```

We want to group the diagnostics by

- all sensors
- all motors
- left side of the robot
- right side of the robot

We can achieve that by creating a configuration file that looks like this (see [example_analyzers.yaml](example/example_analyzers.yaml)):

``` yaml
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
      type: 'diagnostic_aggregator/AnalyzerGroup'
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

Based on this configuration, the [rqt_robot_monitor](https://index.ros.org/p/rqt_robot_monitor) will display the diagnostics information in a well-arranged manner as follows:
![doc/rqt_robot_monitor.png](doc/rqt_robot_monitor.png)

Note that it will also display the highest state per group to allow you to see at a glance which part of the robot is not working properly.
For example in the above image, the left side of the robot is not working properly, because the left camera is in the `ERROR` state.

# Analyzers

The `aggregator_node` will load analyzers to process the diagnostics data.
An analyzer is a plugin that inherits from the [`diagnostic_aggregator::Analyzer`](include/diagnostic_aggregator/analyzer.hpp) class.
Analyzers must be implemented in packages that directly depend on [`pluginlib`](https://index.ros.org/p/pluginlib) and `diagnostic_aggregator`.

The [`diagnostic_aggregator::Analyzer`](include/diagnostic_aggregator/analyzer.hpp) class is purely virtual and derived classes must implement the following methods:

- `init()` - Analyzer is initialized with base path and namespace
- `match()` - Returns true if the analyzer is interested in the status message
- `analyze()` - Returns true if the analyzer will analyze the status message
- `report()` - Returns results of analysis as vector of status messages
- `getPath()` - Returns the prefix path of the analyzer (e.g., "/robot/motors/")
- `getName()` - Returns the name of the analyzer (e.g., "Motors")

Analyzers can choose the value of the error level of their output.
Usually, the error level of the output is the highest error level of the input.
The analyzers are responsible for setting the name of each item in the output correctly.

# Using the aggregator_node

## Configuration

The `aggregator_node` can be configured at launch time like in this example:

``` yaml
pub_rate: 1.0 # Optional, defaults to 1.0
base_path: 'PRE' # Optional, defaults to ""
analyzers:
  motors:
    type: PR2MotorsAnalyzer
  joints:
    type: GenericAnalyzer
    path: 'Joints'
    regex: 'Joint*'
```

The `pub_rate` parameter is the rate at which the aggregated diagnostics will be published.
The `base_path` parameter is the prefix that will be added to the name of each item in the output.

Under the `analyzers` key, you can specify the analyzers that you want to use.
Each analyzer must have a unique name.
Under the name, you must specify the type of the analyzer.
This must be the name of the class that implements the analyzer.
Additional parameters depend on the type of the analyzer.

Any diagnostic item that is not matched by any analyzer will be published by an "Other" analyzer.
Items created by the "Other" analyzer will go stale after 5 seconds, unless they are marked persistent (see below).

The `critical` parameter makes the aggregator react immediately to a degradation in diagnostic state.
This is useful if the toplevel state is parsed by a watchdog for example.

## Persistent items

By default an analyzer decides staleness purely from the age of the last received message: an item that has not been updated within `timeout` is reported as `STALE` (or dropped when `discard_stale` is set), and the "Other" analyzer drops items after 5 seconds.
A publisher can opt out of this for a specific status by adding the reserved key-value pair `persistent_state: True` to `DiagnosticStatus.values` (`DiagnosticStatusWrapper::setPersistentState()` in `diagnostic_updater` does exactly that).

A persistent item

- keeps its last level and message in the aggregated output, so it is never turned `STALE` or discarded,
- gets an extra `last_update_age` value (seconds since the last update), so operators can still tell an old persistent state from a fresh one,
- goes back to the normal timeout behaviour as soon as the publisher sends it again without the key.

This is intended for terminal or latched states, for example the final "Node shutting down" status a node publishes before it exits, or an emergency stop that stays latched.
It is not meant for ordinary operation: a persistent item whose publisher died keeps showing its last level until the aggregator is restarted.
Persistence only covers the lifetime of the aggregator, since `/diagnostics` is not published with transient-local durability.

`GenericAnalyzer` accepts an optional `persistent_timeout` parameter (seconds, default unlimited) to cap how long a persistent item is honoured; after that it is treated like any other item.
Persistent items that end up in the "Other" analyzer are capped by the aggregator-level `other_persistent_timeout` parameter (seconds, default unlimited) instead, since the "Other" analyzer has no configuration of its own.

``` yaml
analyzers:
  ros__parameters:
    other_persistent_timeout: 3600.0 # Optional, cap for persistent items in "Other"
    motors:
      type: diagnostic_aggregator/GenericAnalyzer
      path: Motors
      contains: [ 'motor_driver: ' ]
      timeout: 5.0
      persistent_timeout: 3600.0 # Optional, keep a persistent item for at most one hour
```

## Launching

You can launch the `aggregator_node` like this (see [example.launch.py.in](example/example.launch.py.in)):

``` python
    aggregator = launch_ros.actions.Node(
        package='diagnostic_aggregator',
        executable='aggregator_node',
        output='screen',
        parameters=[analyzer_params_filepath])
    return launch.LaunchDescription([
        aggregator,
    ])
```

You can add analyzers at runtime using the `add_analyzer` node like this (see [example.launch.py.in](example/example.launch.py.in)):

```
    add_analyzer = launch_ros.actions.Node(
        package='diagnostic_aggregator',
        executable='add_analyzer',
        output='screen',
        parameters=[add_analyzer_params_filepath])
    return launch.LaunchDescription([
        add_analyzer,
    ])
```

This node updates the parameters of the `aggregator_node` by calling the service `/analyzers/set_parameters_atomically`.
The `aggregator_node` will detect when a `parameter-event` has introduced new parameters to it.
When this happens the `aggregator_node` will reload all analyzers based on its new set of parameters.
Adding analyzers this way can be done at runtime and can be made conditional.

In the example, `add_analyzer` will add an analyzer for diagnostics that are marked optional:

``` yaml
/**:
  ros__parameters:
    optional:
      type: diagnostic_aggregator/GenericAnalyzer
      path: Optional
      startswith: [ '/optional' ]
```

This will move the `/optional/runtime/analyzer` diagnostic from the "Other" to  "Aggregation" where it will not go stale after 5 seconds and will be taken into account for the toplevel state.

# Basic analyzers

The `diagnostic_aggregator` package provides a few basic analyzers that you can use to aggregate your diagnostics.

## GenericAnalyzer

The [`diagnostic_aggregator::GenericAnalyzer`](include/diagnostic_aggregator/generic_analyzer.hpp) class is a basic analyzer that can be configured to match diagnostics based on their name.
By defining a `path` parameter, you can specify the prefix that will be added to the name of each item in the output.
This way you can group diagnostics by their location or other aspects as demonstrated in the [example](#example).

## AnalyzerGroup

The [`diagnostic_aggregator::AnalyzerGroup`](include/diagnostic_aggregator/analyzer_group.hpp) class is a basic analyzer that can be configured to group other analyzers.
It has itself an `analyzers` parameter that can be filled with other analyzers to group them.

An example of this is (see [example_analyzers.yaml](diagnostic_aggregator/example/example_analyzers.yaml)):

``` yaml
    topology:
      type: 'diagnostic_aggregator/AnalyzerGroup'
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

## DiscardAnalyzer

The [`diagnostic_aggregator::DiscardAnalyzer`](include/diagnostic_aggregator/discard_analyzer.hpp) class is a basic analyzer that discards all diagnostics that match it.
This can be useful if you want to ignore some diagnostics.

## IgnoreAnalyzer

The [`diagnostic_aggregator::IgnoreAnalyzer`](include/diagnostic_aggregator/ignore_analyzer.hpp) will ignore all parameters in its namespace and not match anything.

The difference between the `DiscardAnalyzer` and the `IgnoreAnalyzer` is that the `DiscardAnalyzer` will match diagnostics and discard them, while the `IgnoreAnalyzer` will not match anything.
This means that things that are ignored by the `IgnoreAnalyzer` will still be published in the "Other" analyzer, while things that are discarded by the `DiscardAnalyzer` will not be published at all.

# ROS API

## `aggregator_node`

### Subscribed Topics

- `diagnostics` ([diagnostic_msgs/DiagnosticArray](https://index.ros.org/p/diagnostic_msgs)) - The diagnostics to be aggregated

### Published Topics

- `diagnostics_agg` ([diagnostic_msgs/DiagnosticArray](https://index.ros.org/p/diagnostic_msgs)) - The aggregated diagnostics
- `diagnostics_toplevel_state` ([diagnostic_msgs/DiagnosticStatus](https://index.ros.org/p/diagnostic_msgs)) - The highest state of the aggregated diagnostics

### Parameters

- `*` (map, default: {}) - The analyzers that will be used to aggregate the diagnostics
- `pub_rate` (double, default: 1.0) - The rate at which the aggregated diagnostics will be published
- `path` (string, default: "") - The prefix that will be added to the name of each item in the output
- `other_as_errors` (bool, default: false) - If the 'Other' aggregator (that matches all statuses not matched by any declared aggregator) should treat everything as ERROR.
- `history_depth` (int, default: 1000) - QoS parameter 'keep_last'.
- `critical` (bool, default: false) - Whether state degradations should be published immediately (instead of adhering to the `pub_rate`)
- `publish_values` (bool, default: true) - Whether to fill the values dict in the status after aggregation (false saves bandwidth).

# Tutorials

TODO: Port tutorials #contributions-welcome

## Overview

The `diagnostic_aggregator` contains a ROS node, `aggregator_node`,
that listens to
[diagnostic_msgs/msg/DiagnosticArray](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticArray.html)
messages on the `/diagnostics` topic, processes and categorizes the
data, and republishes on `/diagnostics_agg`. The `aggregator_node`
loads "Analyzer" plugins to perform the diagnostics processing and
categorization. The configuration and setup for each diagnostic
aggregator is specific to each robot and can be determined by users or
developers.

The two analyzers in this package, `GenericAnalyzer` and
`AnalyzerGroup`, hold and categorize diagnostic messages. They're
useful for categorizing components or systems. They can warn when an
item is stale, but do not do additional analysis of the diagnostics.
Other analyzers can be loaded as plugins by the `aggregator_node` on
startup.

The aggregated diagnostic output can be displayed in the
[robot_monitor](robot_monitor) tool. The `robot_monitor` displays
these messages in a hierarchical format. To determine the hierarchy, the
diagnostic aggregator prepends diagnostic status names with a path,
joined with "/". For example:

`prosilica: Frequency Status` \&rarr; `My
Robot/Sensors/Prosilica/prosilica: Frequency Status`

### Example

This shows how an `aggregator_node` might categorize and analyze
diagnostics data from a simple robot.

If a robot had diagnostics from the motor drivers, SICK laser scanner,
Videre camera and a few batteries, the diagnostic input might have
status names: 

```
Left Wheel
Right Wheel
SICK Frequency
SICK Temperature
SICK Connection Status
Stereo Left Camera
Stereo Right Camera
Stereo Analysis
Stereo Connection Status
Battery 1 Level
Battery 2 Level
Battery 3 Level
Battery 4 Level
Voltage Status
```



Using the diagnostic aggregator, we can move these diagnostic messages
into easy to understand categories to display in our `robot_monitor`.
To do this, just prepend the name of the category to the status names,
and separate them with "/". 

```
My Robot/Wheels/Left
My Robot/Wheels/Right
My Robot/SICK/Frequency
My Robot/SICK/Temperature
My Robot/SICK/Connection Status
My Robot/Stereo/Left Camera
My Robot/Stereo/Right Camera
My Robot/Stereo/Analysis
My Robot/Stereo/Connection Status
My Robot/Power System/Battery 1 Level
My Robot/Power System/Battery 2 Level
My Robot/Power System/Battery 3 Level
My Robot/Power System/Battery 4 Level
My Robot/Power System/Voltage Status
```



Using the above input, the Robot Monitor will categorize the data as
follows: 

```
My Robot
  -- Wheels
    -- Left
    -- Right
  -- SICK
    -- etc ...
  -- Stereo
  -- Power System
```



## Analyzers

The `aggregator_node` will load analyzers to store and process the
diagnostic data. Each analyzer inherits from the base class
`diagnostic_aggregator::Analyzer`. Analyzers must be in packages that
depend directly on [pluginlib](https://index.ros.org/p/pluginlib) and
diagnostic_aggregator.

The base analyzer class is the pure virtual
[diagnostic_aggregator::Analyzer](CodeAPI:diagnostic_aggregator/html/classdiagnostic__aggregator_1_1Analyzer.html)
class. All derived classes must implement these methods:

- `init()` - Loads parameters
- `match()` - Returns true/false if interested in viewing a status
  message
- `analyze()` - Analyze a new message
- `report()` - Report results or state
- `getPath()` - Get complete path (anything prepended onto status
  names)
- `getName()` - Get nice name, like "Motors" or "Sensors"

Analyzers can choose the error state for any
[diagnostic_msgs/msg/DiagnosticStatus](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticStatus.html)
message they analyze and report. Generally, the "parent" of an
analyzer has an error state of the maximum of its children, but some
analyzers may have more advanced methods.

The analyzers are responsible for correctly setting the names of each
item they analyze. The `aggregator_node` does not do any checking or
enforcement of the diagnostic status name hierarchy.

### Creating an Analyzer

Users can create Analyzers to load as plugins for different robots. See
the tutorial
[Creating a Diagnostic Analyzer](https://index.ros.org/p/diagnostics)
for details.

## Configuring an Aggregator

For a full tutorial, see the tutorial
[Configuring a Robot's Diagnostic Aggregator](https://index.ros.org/p/diagnostics).

To set up the diagnostic analyzer on a robot, the aggregator is given
parameters that will configure the analyzers. These parameters, below,
are in the private namespace of the aggregator node.


```
pub_rate: 1.0 # Optional, defaults to 1.0
base_path: 'PRE' # Optional, defaults to ""
analyzers:
  motors:
    type: PR2MotorsAnalyzer
  joints:
    type: GenericAnalyzer
    path: 'Joints'
    regex: 'Joint*'
```

 Under each sub namespace under `analyzers`, a
different analyzer is configured. Analyzers can be robot specific, or
they can be general purpose ones like the `GenericAnalyzer`.

Each analyzer needs a special parameter, `type`, in the namespace. The
`type` parameter gives the `aggregator_node` the class name of the
`Analyzer`.

Any diagnostic item that isn't analyzed is analyzed by an "Other"
analyzer, and will still appear in the Robot Monitor. "Other" items,
or remainders, are removed from the diagnostics output after going stale
for 5 seconds.

The `pub_rate` parameter (publish rate of `/diagnostics_agg`) is
optional, and defaults to 1.0. The `base_path` is prepended to all
`/diagnostics_agg` output, and defaults to "" (empty string).

### Launching a Diagnostic Aggregator

To look for an example of an aggregator in use, look in the
"diagnostic_aggregator/demo" directory. Users specify each
`Analyzer` in the private parameter space of the `aggregator_node`,
then start the node. 

```xml
<node pkg="diagnostic_aggregator" type="aggregator_node"
      name="diag_agg" >
  <rosparam command="load" 
            file="$(find diagnostic_aggregator)/demo/pr2_analyzers.yaml" />
</node>
```



## Basic Analyzer Types

In the `diagnostic_aggregator` package, the two analyzer types
provided: `GenericAnalyzer` and `AnalyzerGroup`. The
`GenericAnalyzer` can be used to categorize and track stale items. The
`AnalyzerGroup` categorizes analyzers themselves, allowing users to
"sub-categorize" analyzers.

### GenericAnalyzer

The `GenericAnalyzer` class is useful for categorizing diagnostics
data. It's mostly used for a particular device or category, like a
Hokuyo node or EtherCAT devices. It can be configured to analyze almost
any set of diagnostics data.

For a full tutorial on the `GenericAnalyzer`, see
[Using the GenericAnalyzer](https://index.ros.org/p/diagnostics)

### AnalyzerGroup

The
[AnalyzerGroup](CodeAPI:diagnostic_aggregator/html/classdiagnostic__aggregator_1_1AnalyzerGroup.html)
can load a group of analyzers as a sub group. This can be useful for
analyzing a group of similar items, like 4 different cameras. The
`AnalyzerGroup` can use any type of analyzer as one of the
sub-analyzers.



```
type: AnalyzerGroup
path: Sensors
analyzers:
  base_hk:
    type: GenericAnalyzer
    path: Base Hokuyo
    startswith: base_hokuyo_node
    num_items: 3
  tilt_hk:
    type: GenericAnalyzer
    path: Tilt Hokuyo
    startswith: tilt_hokuyo_node
    num_items: 3
  imu:
    type: GenericAnalyzer
    path: IMU
    startswith: imu_node
    num_items: 3
```



The above example can analyze the instruments on a PR2. The
`AnalyzerGroup` uses the parameter `path` to prepend to all output
names. In the above example,

`tilt_hokuyo_node: Frequency Status` \&rarr; `Sensors/Tilt
Hokuyo/tilt_hokuyo_node: Frequency Status`.

All sub-analyzers should go under the `analyzers` namespace of the
`AnalyzerGroup`. They should be specified in the same way that any
diagnostic analyzer would be specified.

Note: The diagnostic aggregator uses the `AnalyzerGroup` internally,
which is why this is very similar to setting up a diagnostic aggregator.

### DiscardAnalyzer

The `DiscardAnalyzer` is a subclass of the `GenericAnalyzer`. It
will "match" any item that the `GenericAnalyzer` matches, but will
discard the items and not report it.

This is useful for removing a device from a robot, or when setting up a
non-standard robot configuration.

### IgnoreAnalyzer

The `IgnoreAnalyzer` will simply ignore all parameters in its
namespace, and not match or report anything.

The difference between this and the `DiscardAnalyzer` above is that
since the `IgnoreAnalyzer` doesn't match anything, anything that it
is ignoring will be reported in "Other". The `DiscardAnalyzer` will
suppress any output from anything that it matches.

## ROS API

### aggregator_node

Collects diagnostics, loads diagnostic analyzer plugins

#### Subscribed Topics

- `/diagnostics`
  ([diagnostic_msgs/msg/DiagnosticArray](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticArray.html)):
  Raw diagnostics input

#### Published Topics

- `/diagnostics_agg`
  ([diagnostic_msgs/msg/DiagnosticArray](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticArray.html)):
  Processed diagnostics output, at 1.0 Hz (default)
- `/diagnostics_toplevel_state`
  ([diagnostic_msgs/msg/DiagnosticStatus](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticStatus.html)):
  **New in Fuerte:** The toplevel status of /diagnostics_agg published
  with the same rate

#### Parameters

- `~pub_rate` (`double`, default: `1.0`): Rate diagnostics output
  published
- `~base_path` (`string`, default: `" " (empty string)`): Prepended to
  all diagnostics output (ex: "Robot")
- `~analyzers` (`{}`): Load diagnostics analyzers according to these
  params. Each analyzer is initialized in separate namespace.

### analyzer_loader

Loads diagnostic analyzers, verifies initialization OK. Used as
regression test.

#### Parameters

- `~analyzers` (`{}`): Same format as aggregator_node

## Examples and Applications

PR2 robots use the `aggregator_node` and the `robot_monitor` for
diagnostic display. The launch files in "pr2_bringup/pr2.launch"
contain the configuration file for the `aggregator_node`.

The "diagnostic_aggregator/demo" directory has an example of an
`aggregator_node` used for testing and demonstrations.

## Tutorials

- [Adding Analyzers at Runtime](https://index.ros.org/p/diagnostics):
  Use launch files or bonds and a service to add a new set of analyzers
  to the aggregator.
- [Configuring a Robot's Diagnostic Aggregator](https://index.ros.org/p/diagnostics):
  This tutorial will help you set up and configure a diagnostic
  aggregator, using the PR2 as an example. The Aggregator can be
  configured for a robot or type of robot to perform basic analysis on
  the diagnostics.
- [Creating a Diagnostic Analyzer](https://index.ros.org/p/diagnostics):
  An example of how to write your own diagnostic analyzer plug-in for
  the diagnostic_aggregator.
- [Using the GenericAnalyzer](https://index.ros.org/p/diagnostics): Uses
  the `GenericAnalyzer` to analyze diagnostics from EtherCAT devices,
  hardware drivers and robot computers. Shows the complete feature set
  of the `GenericAnalyzer`.

## Troubleshooting

### Errors from diagnostic_aggregator

#### Error: Analyzer fails to load

The `aggregator_node` loads diagnostic analyzers to collect and
analyze diagnostics. These are loaded as plugins. If they fail to load,
you may see:

- An error in the `robot_monitor`, describing the initialization
  failure.
- An error in the ROS console, saying "Analyzer failed to load", or
  "Analyzer failed to initialize"

Analyzers are loaded at startup by the `aggregator_node`. Check your
robot's launch file for a node in package `diagnostic_aggregator`,
type `aggregator_node'. 

```
<node pkg="diagnostic_aggregator" type="aggregator_node"
      name="diagnostic_aggregator" >
  <rosparam command="load" 
            file="$(find some_pkg)/my_analyzers.yaml" />
</node>
```

 The first thing to do
is check the "some_pkg/my_analyzers.yaml" file and make sure it loads.
Make a new launch file "analyzer_load_test.launch"


```
<launch>
  <test pkg="diagnostic_aggregator" type="analyzer_loader"
        name="analyzer_load_test" >
    <rosparam command="load" test-name="load_test"
              file="$(find some_pkg)/my_analyzers.yaml" />
  </node>
</launch>
```

 Use [rostest](https://index.ros.org/p/rostest)
to launch it. 

```
rostest analyzer_load_test.launch
```

 If that passes, you should be OK,
and you may have discovered a bug in the `aggregator_node`.

If that doens't pass, use [rospack](https://index.ros.org/p/rospack) to
find all diagnostic analyzer plugins. 

```
$ rospack plugins --attrib=plugin diagnostic_aggregator
```

 Compare
the list from rospack with the YAML configuration file of the
aggregator. The YAML file should look like this:


```
analyzers:
  motors:
    type: GenericAnalyzer
    path: Motors
    startswith: EtherCAT
  power:
    type: GenericAnalyzer
    path: Power System
    contains: Battery
```

 Each parameter `type` gives a different class
of analyzer to load. Make sure every value for `type` is a valid
plugin. 

```
$ rospack plugins --attrib=plugin diagnostic_aggregator | grep GenericAnalyzer
```



Make sure that all the plugins are built. Check the packages and
dependencies and use [rosmake](https://index.ros.org/p/rosmake) to
rebuild if necessary.

Check the dependencies of the plugin packages. Each package containing
plugins should depend directly on
[pluginlib](https://index.ros.org/p/pluginlib) and
diagnostic_aggregator.
