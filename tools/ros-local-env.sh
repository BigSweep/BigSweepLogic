#!/usr/bin/env bash
# Source before starting the manager or ROS tools. All robot nodes run onboard.
# Explicitly replace inherited Wi-Fi-bound DDS settings; no internet probes.
_bigsweep_tools_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
# Humble adds a duplicate lo interface if LOCALHOST_ONLY=1 with explicit XML.
# The XML itself restricts all DDS transport/discovery to loopback.
export ROS_LOCALHOST_ONLY=0
export CYCLONEDDS_URI="file://${_bigsweep_tools_dir}/config/cyclonedds-local.xml"
unset _bigsweep_tools_dir
