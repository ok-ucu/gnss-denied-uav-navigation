# Passive sensor continuity

**PASS for continuous camera and IMU delivery during the measured 20 s window. Clock delivery was continuous at this observation scale, with seven 2 ms simulation timestamp gaps.**

| ROS topic | Count | Host arrival rate, Hz | Sim timestamp rate, Hz | Host arrival p95 gap, ms | Host max gap, ms |
|---|---:|---:|---:|---:|---:|
| `/camera/image_raw` | 605 | 30.257 | 30.303 | 33.874 | 50.855 |
| `/imu` | 3,995 | 199.724 | 200.000 | 7.012 | 9.843 |
| `/clock` | 19,967 | 998.346 | 999.650 | 1.088 | 8.490 |

Measured simultaneously after each topic first produced a typed message. Host reception uses `monotonic_ns()`; rates use inter-sample intervals divided by each stream's first-to-last span. ROS stamps use simulation time and are assessed independently. All streams had zero invalid, duplicate or backward simulation timestamps and no host interarrival gap over 100 ms. Camera stamps stepped by 33 ms throughout, IMU by 5 ms, and clock by 1 ms except seven 2 ms increments. This establishes seven missing nominal clock ticks at the subscriber. The evidence does not identify whether omission occurred at publication, bridge or subscriber. The camera's largest wall gap occurred without a missing 33 ms source tick.

Each received image had a 640×480 RGB8 layout and matching byte count. All observed IMU angular velocity and acceleration components were finite. Raw per-message metadata and IMU values are in the CSVs, with aggregate values in `continuity.json` and interval histograms in `stamp-gaps.log`. Acquisition-to-host latency, precise cross-sensor alignment, image content and behavior outside the window were NOT TESTED.

Container, Gazebo and ROS bridge exited 0. No force cleanup or OOM was recorded. See `container-status.log` and `shutdown.log`.
