#!/usr/bin/env bash
# Source in each Husky shell that runs the OmniVLA camera, adapter, or ROS checks.
# This changes only the current shell and its child processes.
source /etc/clearpath/setup.bash
# Use the domain configured by Clearpath; this Husky was observed on 42.
# Override only for a deliberate, robot-specific installation.
export ROS_DOMAIN_ID="${OMNIVLA_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-42}}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_BUILTIN_TRANSPORTS
