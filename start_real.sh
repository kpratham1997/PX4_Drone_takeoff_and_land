#!/bin/bash

echo "Performing a comprehensive shutdown of existing drone processes..."

# Kill any lingering PX4 or MicroXRCEAgent processes for a clean start.
# This ensures no old instances interfere with the new connection.
pkill -9 -f 'px4'
pkill -9 -f 'MicroXRCEAgent'

sleep 1 # Give processes a moment to terminate

echo "Clean up complete. Starting MicroXRCEAgent for real drone."

# --- Start processes in separate terminals ---

echo "Starting MicroXRCEAgent..."
# This command starts the agent in a new terminal with the specified serial device and baud rate.
# The `exec bash` command keeps the terminal open after the agent is launched.
gnome-terminal --title="MicroXRCEAgent" -- bash -c "MicroXRCEAgent serial --dev /dev/ttyTHS1 --baudrate 921600; exec bash"

echo "All commands started in separate terminals. The drone's PX4 firmware is already running on the flight controller. You can now run your ROS 2 node."
