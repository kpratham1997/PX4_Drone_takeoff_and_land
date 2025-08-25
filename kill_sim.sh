#!/bin/bash
# A comprehensive script to kill all background simulation processes and GUI windows.

echo "Performing a comprehensive shutdown of all simulation processes and windows..."

# Use a combination of killall and pkill for maximum effectiveness.
# killall targets processes by their exact name.
killall -q gzserver gzclient px4 MicroXRCEAgent qgroundcontrol make

# pkill -9 -f targets by the full command line, which is more robust.
# The '&&' ensures a chained execution.
pkill -9 -f 'px4'
pkill -9 -f 'gazebo'
pkill -9 -f 'make'
pkill -9 -f 'QGroundControl'
pkill -9 -f 'gz' 

sleep 2 # Give processes a moment to terminate

# Close the graphical windows using wmctrl. This requires wmctrl to be installed.
# The -c flag sends a close signal to the window with the matching title.
wmctrl -c "QGroundControl"
wmctrl -c "Gazebo"

echo "All simulation processes and windows have been terminated. You can now start a new simulation."
