# test_diagnostic_aggregator (ROS 1 only)

The separate `test_diagnostic_aggregator` package exists on the [ROS 1 branch](https://github.com/ros/diagnostics/tree/noetic-devel/test_diagnostic_aggregator). The ROS 2 aggregator tests are part of the [`diagnostic_aggregator` package](../diagnostic_aggregator/README.md#testing-and-troubleshooting), in its [test directory](../diagnostic_aggregator/test/).

To run the ROS 2 tests from a built source workspace:

```bash
colcon test --packages-select diagnostic_aggregator
colcon test-result --verbose
```
