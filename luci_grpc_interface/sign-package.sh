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

# NOTE: it is assumed that this file is at the root dir of the package, that is its next to package.xml file

PACKAGE_PATH="../*.deb"
FILE=$(basename $PACKAGE_PATH)
echo "FILE: $FILE"

# List key being used for action debugging, should match keyid output from import step
echo "SIGNING ID ${KEY_ID}"

# Sign the package
dpkg-sig -k ${KEY_ID} --sign builder ../$FILE --verbose
