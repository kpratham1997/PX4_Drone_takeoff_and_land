#!/bin/bash

# Define the directory where your PX4-Autopilot is located.
PX4_DIR="$HOME/PX4-Autopilot"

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


# --- Start processes in separate terminals ---

echo "Starting MicroXRCEAgent..."
gnome-terminal --title="MicroXRCEAgent" -- bash -c "MicroXRCEAgent udp4 -p 8888; exec bash"

echo "Starting PX4 SITL simulation..."
gnome-terminal --title="PX4 SITL" -- bash -c "cd $PX4_DIR && make px4_sitl gz_x500 x=0 y=0 z=0; exec bash"

echo "Starting QGroundControl..."
gnome-terminal --title="QGroundControl" -- bash -c "flatpak run --device=all org.mavlink.qgroundcontrol; exec bash"

echo "All commands started in separate terminals. You can now run your ROS 2 node."
