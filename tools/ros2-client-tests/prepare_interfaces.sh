#!/bin/bash
set -euo pipefail
mkdir -p /tmp/client-interfaces/src
cp -r /client-tests/interfaces/browser_test_interfaces /tmp/client-interfaces/src/
cd /tmp/client-interfaces
colcon build --packages-select browser_test_interfaces
