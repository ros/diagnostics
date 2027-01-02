General information about this repository, including legal information, build instructions and known issues/limitations, are given in [README.md](../README.md) in the repository root.
# The diagnostic_updater package

This package is used to implement the collection of diagnostics information.

## Overview
It can for example update the state of sensors or actors of the robot.
Common tasks include
* Publish the status of a sensor topic from a device driver
* Report that a hardware device is closed
* Send an error if a value is out bounds (e.g. temperature)

## Example
The file [example.cpp](src/example.cpp) contains an example of how to use the diagnostic_updater.

## C++ and Python API
The main classes are:

### DiagnosticStatusWrapper
This class is used to create a diagnostic message. 
It simplifies the creation of the message by providing methods to set the level, name, message and values.
There is also the possibility to merge multiple DiagnosticStatusWrapper into one.

### Updater
This class is used to collect the diagnostic messages and to publish them.

When a task is added, the updater immediately publishes a placeholder status
("Node starting up", level `starting_up_status`, default `OK`).
Symmetrically, the optional `shutting_down_status` constructor argument makes the
updater publish a final status ("Node shutting down") for every task when the node
goes away, so that consumers such as `diagnostic_aggregator` see an explicit message
instead of waiting for a stale timeout.
It is disabled by default.

* C++: the final status is published automatically from a pre-shutdown callback on
  the node's context, i.e. right before `rclcpp::shutdown()` tears the context down
  (this also covers Ctrl-C). It can also be changed at runtime with
  `setShuttingDownStatus()`.
* Python: `rclpy` has no pre-shutdown hook, so `Updater.shutdown()` must be called
  explicitly before `rclpy.shutdown()` or `node.destroy_node()`.

Delivery of the final message is best effort, since the process usually exits
right after it is published.

### DiagnosedPublisher
A ROS publisher with included diagnostics. 
It diagnoses the frequency of the published messages.

## Parameters

## Parameters

- **`diagnostic_updater.period`** (double, default: `1.0`)  
  Sets the publishing period (in seconds) for the diagnostic updater. This overrides the value set in the constructor of `diagnostic_updater`.

- **`diagnostic_updater.use_fqn`** (bool, default: `false`)  
  If `true`, diagnostics are published using the fully qualified ROS node name (e.g. `/ns/node_name`) instead of `node_name`.  

## Diagnostic Updater API

diagnostic_updater provides a variety of C++ utilities to assist in
integrating diagnostics with your software. Common updater tasks
include:

- publishing the status of a sensor data topic on a device driver
- reporting that a hardware device is closed
- reporting an error when a value is out of bounds, e.g. temperature It
  also provides a Python API very similar to the C++ API

### Examples and Tutorials

A working example of a diagnostic_updater can be found in
[diagnostic_updater/src/example.cpp](http://www.ros.org/doc/api/diagnostic_updater/html/example_8cpp_source.html).
This example goes through some of the most common uses of an updater.

### API Stability

The documented C++ API is widely used and should be considered stable.

### diagnostic_updater::DiagnosticStatusWrapper

The
[diagnostic_updater::DiagnosticStatusWrapper](http://www.ros.org/doc/api/diagnostic_updater/html/classdiagnostic__updater_1_1DiagnosticStatusWrapper.html)
class eases the pain of filling out a
[diagnostic_msgs/msg/DiagnosticStatus](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticStatus.html)
message. It handles setting the summary, possibly with `printf`-type
formatting of the message field, and setting of key-value pairs with
type-conversion and formatting of the values. It also has facilities for
merging multiple
[diagnostic_msgs/msg/DiagnosticStatus](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticStatus.html)
messages without losing information in the status message.

### diagnostic_updater::Updater

The
[diagnostic_updater::Updater](http://www.ros.org/doc/api/diagnostic_updater/html/classdiagnostic__updater_1_1Updater.html)
class manages a set of diagnostic update functions, and their periodic
publication.

### diagnostic_updater::DiagnosedPublisher

Monitoring a topic's frequency, a common diagnostics feature, and the
validity of its timestamps can be done using pre-packaged diagnostic
update functions. A
[diagnostic_updater::DiagnosedPublisher](http://www.ros.org/doc/api/diagnostic_updater/html/classdiagnostic__updater_1_1DiagnosedPublisher.html)
wraps a Publisher and standard diagnostics that relate to it in a single
class.

Topics with expected frequency lower than 1 Hz are supported. However,
`DiagnosedPublisher` will report the
[diagnostic_updater::TimeStampStatus](https://docs.ros.org/en/api/diagnostic_updater/html/classdiagnostic__updater_1_1TimeStampStatus.html)
task in WARNING state for the periods when no message came. If you want
to work around this limitation and report the timestamp status as OK in
the empty periods, you have to manually create a task of type
[diagnostic_updater::SlowTimeStampStatus](https://docs.ros.org/en/api/diagnostic_updater/html/classdiagnostic__updater_1_1SlowTimeStampStatus.html)
and use it together with a
[diagnostic_updater::FrequencyStatus](https://docs.ros.org/en/api/diagnostic_updater/html/classdiagnostic__updater_1_1FrequencyStatus.html)
task instead of the `DiagnosedPublisher`.

## Tutorials

See
[diagnostic_updater/src/example.cpp](http://docs.ros.org/api/diagnostic_updater/html/example_8cpp_source.html).
