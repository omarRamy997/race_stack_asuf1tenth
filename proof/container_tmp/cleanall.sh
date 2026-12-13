#!/bin/bash
# Kill every ROS node in the container without the pkill self-match bug:
# resolve PIDs first, exclude our own process tree, then kill by PID.
SELF=$$
PIDS=$(pgrep -f 'ws/install|/opt/ros/jazzy/lib' | grep -v "^$SELF$")
[ -n "$PIDS" ] && kill -INT $PIDS 2>/dev/null
sleep 3
PIDS=$(pgrep -f 'ws/install|/opt/ros/jazzy/lib' | grep -v "^$SELF$")
[ -n "$PIDS" ] && kill -9 $PIDS 2>/dev/null
sleep 2
LEFT=$(pgrep -af 'ws/install|/opt/ros/jazzy/lib' | grep -v "^$SELF " | grep -v cleanall)
if [ -z "$LEFT" ]; then echo "CONTAINER ROS: ALL STOPPED"; else echo "STILL RUNNING:"; echo "$LEFT"; fi
