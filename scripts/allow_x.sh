#!/bin/bash
# Allow programs in the container (running as your same user id) to open
# windows on your screen. Needed once after every login.
xhost +SI:localuser:"$(id -un)"
