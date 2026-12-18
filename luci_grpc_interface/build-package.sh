#!/bin/bash
# Copyright 2026 LUCI Mobility, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

rm -rf debian

# Note it is assumed that this file is at the root dir of the package, that is its next to package.xml file
source /opt/ros/humble/setup.bash

# Setup .deb file rules
rosdep init

# luci_messages is not in the public ROS index, so tell rosdep which apt package provides it. Without
# this bloom cannot resolve the dependency and no debian/ folder is generated. The workflow builds
# and sources luci_messages for compiling, this only fills in the .deb's Depends line.
cat > /etc/ros/rosdep/luci.yaml <<'EOF'
luci_messages:
  ubuntu:
    jammy: [ros-humble-luci-messages]
EOF
echo "yaml file:///etc/ros/rosdep/luci.yaml" > /etc/ros/rosdep/sources.list.d/30-luci.list

rosdep update
bloom-generate rosdebian

# Build deb file
fakeroot debian/rules binary
