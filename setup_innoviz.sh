#!/bin/bash
# setup_container.sh
# Run as root inside the container after container recreation/reset.
# Usage (from host): docker exec -u root <container> bash /path/to/setup_container.sh

set -e

echo "=========================================="
echo "Registering workspace shared library paths..."
echo "=========================================="

find /opt/autoware /home/aw/m8_ws/install /home/aw/nebula_test_ws/install -type d -name 'lib' > /etc/ld.so.conf.d/ros2-autoware.conf
echo '/opt/ros/humble/lib' >> /etc/ld.so.conf.d/ros2-autoware.conf
echo '/opt/ros/humble/lib/x86_64-linux-gnu' >> /etc/ld.so.conf.d/ros2-autoware.conf
ldconfig

echo ""
echo "Verifying key libraries are now resolvable..."
ldconfig -p | grep -E "libautoware_internal_debug_msgs|libnebula_ouster_decoders|libddsc|libcomponent_manager" || echo "WARNING: one or more expected libraries not found — check paths above."

echo "=========================================="
echo "Granting network capabilities to component_container (needed for Innoviz raw sockets)..."
echo "=========================================="

setcap cap_net_raw,cap_net_admin=eip /opt/ros/humble/lib/rclcpp_components/component_container
getcap /opt/ros/humble/lib/rclcpp_components/component_container

echo "=========================================="
echo "Setup complete."
echo "=========================================="
