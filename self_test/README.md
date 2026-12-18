General information about this repository, including legal information, build instructions and known issues/limitations, are given in [README.md](../README.md) in the repository root.

# The self_test package
This package can be used to implement self tests for ROS packages.

# Overview
It publishes a service for the node to call to perform the self test.
This then performs multiple user-defined checks on the node and reports the results.

# Example
The file [selftest_example.cpp](example/selftest_example.cpp) contains an example of how to use the self_test package.

When we then call `$ ros2 run self_test run_selftest` we get the following output:
```
[INFO] [...] [...]: Self test FAILED for device with id: [12345]
[INFO] [...] [...]: 1) Pretest
[INFO] [...] [...]: 	Pretest completed successfully.
[INFO] [...] [...]: 2) ID Lookup
[INFO] [...] [...]: 	ID Lookup successful
[INFO] [...] [...]: 3) Exception generating test
[ERROR] [...] [...]: 	Uncaught exception: we did something that threw an exception
[INFO] [...] [...]: 4) Value generating test
[INFO] [...] [...]: 	We successfully changed the value.
[INFO] [...] [...]: 	[some value] 42
[INFO] [...] [...]: 5) Value testing test
[INFO] [...] [...]: 	We observed the change in value
```

# C++ API
The `TestRunner` class is the main class for self tests.
It has a method `_add` which must be used to add the specific test as callback methods.
The `TestRunner` then advertises the relevant `self_test` service and calls the aforemntioned callbacks when requested.

# Nodes
## run_selftest
This node is used to call the self test service.

## Running a Self-Test

You can get a list of the available subtests with the rosservice
command:

```
$ rosservice list | grep "/self_test$"
/hokuyo_node/self_test
```



You can then run the self test using rosservice:

```
$ rosservice call /hokuyo_node/self_test
```



You can get different output with the *deprecated* `run_selftest`
node: 

```
$ rosrun self_test run_selftest /hokuyo_node/self_test
```



## C++ API

The
[self_test::TestRunner](http://www.ros.org/doc/api/self_test/html/classself__test_1_1TestRunner.html)
class will advertise a service "self_test". When called, it will
perform a check on the node's connection status, and any other checks a
developer wants to perform on a node or device.

An example use of the self_test package's API can be found in
[self_test/src/selftest_example.cpp](https://github.com/ros/diagnostics/blob/hydro-devel/self_test/src/selftest_example.cpp).

### Stability and Status

The documented C++ and ROS API should be considered stable.

### self_test::TestRunner

self_test contains the
[self_test::TestRunner](http://www.ros.org/doc/api/self_test/html/classself__test_1_1TestRunner.html)
class that can be used to sequence a set of tests to be run in order to
test a device. It advertises a self_test service. When the service is
called, the `self_test::TestRunner` calls the tests that have been
defined in order, and combines the results into a
[diagnostic_msgs/msg/DiagnosticStatus](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticStatus.html)
array (see the service definition
[diagnostic_msgs/srv/SelfTest](https://docs.ros.org/en/rolling/p/diagnostic_msgs/srv/SelfTest.html)).
A detailed example can be found in
[self_test/src/selftest_example.cpp](https://github.com/ros/diagnostics/blob/hydro-devel/self_test/src/selftest_example.cpp).

## Nodes

### selftest_rostest

A rostest that runs a self-test and reports success if the self-test
passed.

#### Parameters

- `~node_to_test` (`string`, default: `""`): Name of the node to run the
  self-test on.
- `~max_delay` (`string`, default: `60`): Maximum amount of time to wait
  for the `self_test` service to show up.
