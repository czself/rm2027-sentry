#!/usr/bin/env python3
"""Build/run the production Tracker/EKF regression without starting ROS nodes.

Source the installed ROS setup first, then run this script. Generated message
headers, compatibility forwarding headers, and the executable stay in /tmp and
are removed on exit. No package installation or hardware access is performed.
"""
import os
from pathlib import Path
import subprocess
import tempfile


def main():
    distro = os.environ.get("ROS_DISTRO")
    if not distro:
        raise SystemExit("Source /opt/ros/<distro>/setup.bash before running this test")
    ros = Path("/opt/ros") / distro
    tracker = Path(__file__).resolve().parents[1]
    interfaces = tracker.parent / "auto_aim_interfaces"
    with tempfile.TemporaryDirectory(prefix="sentry-tracker-", dir="/tmp") as tmp:
        build = Path(tmp)
        subprocess.run([
            "cmake", "-S", str(interfaces), "-B", str(build / "interfaces"),
            "-DBUILD_TESTING=OFF", "-DPython3_EXECUTABLE=/usr/bin/python3",
        ], check=True)
        subprocess.run([
            "cmake", "--build", str(build / "interfaces"),
            "--target", "auto_aim_interfaces__cpp", "--parallel", "1",
        ], check=True)
        compat = build / "compat"
        for name in ("LinearMath/Quaternion", "LinearMath/Matrix3x3", "convert"):
            # Humble provides .h; newer ROS distributions renamed these to .hpp.
            # These forwarding headers use the installed implementation unchanged.
            if not (ros / "include/tf2/tf2" / (name + ".h")).exists():
                header = compat / "tf2" / (name + ".h")
                header.parent.mkdir(parents=True, exist_ok=True)
                header.write_text("#include <tf2/" + name + ".hpp>\n")
        executable = build / "tracker_state_test"
        command = [
            "g++", "-std=c++17", "-O0", "-g0", "-Wall", "-Wextra", "-Werror",
            "-I" + str(compat), "-I" + str(tracker / "include"),
            "-I/usr/include/eigen3", "-I" + str(build / "interfaces/rosidl_generator_cpp"),
        ]
        for include in sorted((ros / "include").iterdir()):
            if include.is_dir():
                command += ["-isystem", str(include)]
        command += [
            str(tracker / "test/tracker_state_test.cpp"),
            str(tracker / "src/tracker.cpp"), str(tracker / "src/extended_kalman_filter.cpp"),
            "-L" + str(ros / "lib"), "-Wl,-rpath," + str(ros / "lib"),
            "-lrclcpp", "-lrcutils", "-ltf2", "-o", str(executable),
        ]
        subprocess.run(command, check=True)
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
