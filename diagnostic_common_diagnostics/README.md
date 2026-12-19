General information about this repository, including legal information, build instructions and known issues/limitations, is given in [README.md](../README.md) in the repository root.

# The diagnostic_common_diagnostics package

This package provides generic nodes for monitoring a Linux host. All nodes publish diagnostic information on `/diagnostics` ([diagnostic_msgs/msg/DiagnosticArray](https://docs.ros.org/en/rolling/p/diagnostic_msgs/msg/DiagnosticArray.html)).
The CPU, RAM, disk and sensor monitors use `diagnostic_updater`, including its [publication period parameter](../diagnostic_updater/README.md#parameters).

## Nodes

Except for the NTP monitor's application arguments, the settings below are ROS 2 parameters passed with `--ros-args -p name:=value`.

### cpu_monitor.py

The CPU monitor reports average CPU load and per-core readings using `psutil`. It publishes `WARN` if any core's average exceeds the warning threshold, otherwise `OK`.
The default node name is `cpu_monitor_<hostname>`, with non-alphanumeric hostname characters replaced by underscores.

- `warning_percentage` (integer, default `90`) - Warning threshold in percent.
- `window` (integer, default `1`) - Number of readings to average.

```bash
ros2 run diagnostic_common_diagnostics cpu_monitor.py --ros-args -p warning_percentage:=80 -p window:=5
```

### ram_monitor.py

The RAM monitor reports average memory usage using `psutil`. It publishes `WARN` if the average exceeds the warning threshold, otherwise `OK`.
The default node name is `ram_monitor_<hostname>` (with the same hostname normalization as the CPU monitor).

- `warning_percentage` (integer, default `90`) - Warning threshold in percent.
- `window` (integer, default `1`) - Number of readings to average.

### hd_monitor.py

The disk monitor uses `shutil.disk_usage` to measure the available space on the filesystem containing a specified path. With the default thresholds, it reports:

- `OK` for more than 5% free space.
- `WARN` for more than 1% and at most 5% free space.
- `ERROR` for at most 1% free space.

Parameters:

- `path` (string, default `~`) - Existing path on the filesystem to check. The home directory is the default.
- `free_percent_low` (integer, default `5`) - Warning threshold in percent.
- `free_percent_crit` (integer, default `1`) - Error threshold in percent.

```bash
ros2 run diagnostic_common_diagnostics hd_monitor.py --ros-args -p path:=/ -p free_percent_low:=10
```

### ntp_monitor.py

The NTP monitor uses `ntplib` to query an NTP server and report the offset of the system clock. It reports `WARN` when the absolute offset exceeds the warning tolerance, `ERROR` when it exceeds the error tolerance or the NTP request fails, and `OK` when it is below the warning tolerance.
All tolerances and reported offsets are in **microseconds**.

The following are command-line arguments (before `--ros-args`):

- `--ntp_hostname` (default `0.pool.ntp.org`) - NTP server hostname.
- `--ntp_port` (default `123`) - NTP server port.
- `--offset-tolerance` (default `500`) - Warning tolerance in microseconds.
- `--error-offset-tolerance` (default `5000000`) - Error tolerance in microseconds. It must exceed the warning tolerance.
- `--diag-hostname` - Host name used in the diagnostic status; defaults to the local hostname.
- `--no-self-test` - Disable the additional self-offset status, which is enabled by default.
- `--self_offset-tolerance` (default `500`) - Accepted for compatibility, but currently unused. The self-offset status uses the same server and tolerances as the NTP offset status.

The ROS parameter `frequency` (double, default `10.0`) controls the check and publication frequency in Hz.

```bash
ros2 run diagnostic_common_diagnostics ntp_monitor.py --ntp_hostname 0.pool.ntp.org --offset-tolerance 1000 --error-offset-tolerance 10000 --ros-args -p frequency:=1.0
```

Run `ros2 run diagnostic_common_diagnostics ntp_monitor.py --help` for the application arguments.

### sensors_monitor.py

The sensor monitor reads temperature, voltage and fan speed measurements with the `sensors` command from [lm-sensors](https://packages.debian.org/sid/lm-sensors).
It compares measurements with the thresholds reported by the sensors: high temperature produces `WARN`, critical temperature or voltage outside the allowed range produces `ERROR`, and fan speed below the minimum produces `ERROR` unless fan warnings are disabled.
The default node name is `sensors_monitor_<hostname>` (with the same hostname normalization as the CPU monitor).

- `ignore_fans` (bool, default `false`) - Suppress low fan speed errors while still reporting fan speed measurements.

### tf_monitor.py (ROS 1 only)

The TF monitor has not been ported to ROS 2. See the [historical ROS 1 package documentation](https://github.com/ros/diagnostics/tree/noetic-devel/diagnostic_common_diagnostics) for its original functionality.
