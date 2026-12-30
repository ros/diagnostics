General information about this repository, including legal information, build instructions and known issues/limitations, is given in [README.md](../README.md) in the repository root.

# The self_test package

This package provides a service for running user-defined self-tests in a ROS 2 node. A `TestRunner` executes the registered tests in order and returns their diagnostic statuses, a hardware identifier and an overall pass/fail result.

## Example

The [selftest_example.cpp](example/selftest_example.cpp) demonstrates how to register several tests, set a hardware ID, and share state between tests.

Start the example node:

```bash
ros2 run self_test selftest_example
```

In another terminal, run its self-test using the node's name:

```bash
ros2 run self_test run_selftest /self_test_example_node
```

The client prints the overall result and the diagnostic level, message and key-value data for each test. The example uses the hardware ID `12345`.

## Running a self-test

List the available self-test services:

```bash
ros2 service list -t | grep '/self_test '
```

Call a service directly, for example:

```bash
ros2 service call /self_test_example_node/self_test diagnostic_msgs/srv/SelfTest '{}'
```

Alternatively, use `ros2 run self_test run_selftest NODE_NAME`, where `NODE_NAME` is the fully qualified name of the node providing the self-test service. The client waits for `NODE_NAME/self_test` to become available, sends the request and prints the test results.

## C++ API

[`self_test::TestRunner`](include/self_test/test_runner.hpp) advertises a [`diagnostic_msgs/srv/SelfTest`](https://docs.ros.org/en/rolling/p/diagnostic_msgs/srv/SelfTest.html) service on `<node_name>/self_test` in the node's namespace.
It inherits task registration from `diagnostic_updater::DiagnosticTaskVector`.
Use `add()` to register named diagnostic callbacks, `removeByName()` to remove one, and `setID()` in a test to supply the hardware ID.
Callbacks receive a `diagnostic_updater::DiagnosticStatusWrapper` to populate with their result.

The runner executes the callbacks in the registered order. It reports an uncaught `std::exception` as an error in the corresponding diagnostic status. The service response includes the device ID, one [`diagnostic_msgs/msg/DiagnosticStatus`](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticStatus.html) per test, and `passed`, which is false if a test reports `ERROR` or a higher level.

See the [ROS 2 API reference](https://docs.ros.org/en/rolling/p/self_test/) for details.
