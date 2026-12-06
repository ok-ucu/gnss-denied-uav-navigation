# MAVROS TIMESYNC · FAIL ROS 2 initialization

One authorized run of check_timesync.sh at source 4d12cbbdee58192d2fb886992c558ee764ca3cc1 using the approved immutable image eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf and network none. The verified bind mount allowed mkdir /evidence/results. The new directory was empty at exit.

First failure: /opt/ros/jazzy/setup.bash: line 8: AMENT_TRACE_SETUP_FILES: unbound variable.
check_timesync.sh line 3 enables nounset and line 11 sources Jazzy. Overlay setup at line 12 and all probe cases were not reached. MAVROS startup and TIMESYNC are NOT TESTED. Container and launcher exit 1. External cleanup PASS: PID 0, no OOM, docker rm succeeded and subsequent inspect returned No such container. No retry or source changes. Phase 1 HOLD.
