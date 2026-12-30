General information about this repository, including legal information, build instructions and known issues/limitations, is given in [README.md](../README.md) in the repository root.

# The diagnostic_updater package

This package provides C++ and Python utilities for collecting and publishing diagnostics. Common tasks include:

- Publishing the status of a sensor topic from a device driver.
- Reporting that a hardware device is closed.
- Reporting an error when a value (such as temperature) is out of bounds.

## Examples

The [C++ example](src/example.cpp) and [Python example](diagnostic_updater/example.py) demonstrate how to register diagnostic tasks, set a hardware ID, and monitor topic frequency and timestamps.
The C++ example is installed as an executable:

```bash
ros2 run diagnostic_updater example
```

See the [ROS 2 API reference](https://docs.ros.org/en/rolling/p/diagnostic_updater/) for the full C++ and Python APIs.

## C++ and Python API

### DiagnosticStatusWrapper

`DiagnosticStatusWrapper` simplifies creating a [`diagnostic_msgs/msg/DiagnosticStatus`](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticStatus.html).
It provides methods to set or merge the diagnostic level and summary message, and add key-value data.

### Updater

`Updater` manages a list of diagnostic tasks and periodically runs them to collect and publish diagnostic messages on `/diagnostics` as a [`diagnostic_msgs/msg/DiagnosticArray`](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticArray.html).
Use `add()` to register a task and `setHardwareID()` to identify the monitored hardware. The `force_update()` method requests an update outside the regular publication interval.

### DiagnosedPublisher and topic diagnostics

`DiagnosedPublisher` wraps a ROS publisher and monitors the frequency of published messages and the validity of their header timestamps.
For diagnostics independent of the publishing operation, use `TopicDiagnostic` (frequency and timestamps) or `HeaderlessTopicDiagnostic` (frequency only), and call `tick()` whenever an event occurs.

`FrequencyStatus` checks the measured frequency over a configurable window. It reports `WARN` for a frequency outside the configured, tolerance-adjusted bounds and `ERROR` if no events occurred in the window.
`TimeStampStatus` checks the delay between the supplied timestamp and the time it is recorded. It reports `WARN` if no valid timestamp data was recorded since the previous diagnostic update, and `ERROR` for timestamps outside the configured delay bounds.

Even when a low publication frequency is expected, an update interval with no messages can therefore produce an empty-window or timestamp warning/error. Choose the diagnostic update period and the frequency window to suit the expected event rate. If the messages do not carry timestamps, use `HeaderlessTopicDiagnostic` or `FrequencyStatus`. Applications that need different timestamp behavior during empty intervals can implement a custom `DiagnosticTask`.

## Parameters

- **`diagnostic_updater.period`** (double, default `1.0`) - Publication period in seconds. A configured ROS parameter overrides the period supplied to the `Updater` constructor.
- **`diagnostic_updater.use_fqn`** (bool, default `false`) - Use the fully qualified ROS node name (e.g. `/ns/node_name`) in diagnostic status names instead of the node's short name.
