#!/bin/bash

echo "Performing a comprehensive shutdown of all real drone processes..."

# Kill the MicroXRCEAgent.
pkill -9 -f 'MicroXRCEAgent'

echo "MicroXRCEAgent has been terminated."
