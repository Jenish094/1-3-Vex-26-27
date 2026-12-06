# cppconvertapp

This Windows command-line utility converts the robot's SD-card recording into a
replayable PROS C++ routine.

## Build on Windows

From this directory, use CMake:

```powershell
cmake -S . -B build
cmake --build build --config Release
```

The executable is `build\Release\cppconvertapp.exe`.

## Convert a recording

Copy `/usd/recording.csv` from the robot SD to the computer, then run:

```powershell
.\build\Release\cppconvertapp.exe recording.csv recorded_auton.cpp
```

The recorder starts odometry and logs field X/Y, IMU-derived heading, motor telemetry, and the
commands for all nine motors at a 10 ms interval. For power-command samples, the converter
preserves each motor's measured RPM and playback uses velocity control to better match the pace
of the recording. The live IMU heading also provides bounded correction to powered drivetrain
commands to reduce turn drift. Brake and position-target commands are replayed as recorded.
Translation is not corrected against field-position errors, so the starting position and
orientation must match the recording. Legacy command-only recordings replay their original power commands, and legacy
pose-only CSV files still convert to the odometry-feedback `robot.follow(...)` path format.

## Web version

The web version is on https://cppconvert.jenish.tech
