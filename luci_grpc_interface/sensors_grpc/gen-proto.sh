#!/bin/bash
# Copyright 2025 LUCI Mobility, Inc.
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

set -e

USAGE="Usage: gen-proto.sh CMAKE_CURRENT_SOURCE_DIR CMAKE_BINARY_DIR CMAKE_CURRENT_BINARY_DIR"

if [[ ${1} == "-h" || ${1} == "--help" ]]; then
    echo ${USAGE}
    exit 0
fi

if [[ -z ${1} ]]; then
    echo >&2 "Missing CMAKE_CURRENT_SOURCE_DIR operand"
    echo >&2 ${USAGE}
    exit 1
fi

if [[ -z ${2} ]]; then
    echo >&2 "Missing CMAKE_BINARY_DIR operand"
    echo >&2 ${USAGE}
    exit 1
fi

if [[ -z ${3} ]]; then
    echo >&2 "Missing CMAKE_CURRENT_BINARY_DIR operand"
    echo >&2 ${USAGE}
    exit 1
fi

CMAKE_CURRENT_SOURCE_DIR=${1}
CMAKE_BINARY_DIR=${2}
CMAKE_CURRENT_BINARY_DIR=${3}

# Directory to search for imports
PROTO_PATH=${CMAKE_CURRENT_SOURCE_DIR}
PROTOFILE_PATH=${CMAKE_CURRENT_SOURCE_DIR}/sensors.proto

PROTOC=protoc
# Protoc does not search the PATH when looking for plugins,
# so we must provide the full path.
CPP_PLUGIN=$(which grpc_cpp_plugin)
echo $CPP_PLUGIN

PLUGIN=protoc-gen-grpc=${CPP_PLUGIN}
OUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/generated_code/sensors_grpc
HASH_FILE=${OUTPUT_DIR}/proto-hash.md5

mkdir -p ${OUTPUT_DIR}

if md5sum --check ${HASH_FILE}; then
    echo "Skipping protobuf generation"
    exit 0
else
    echo "Proto change detected. Generating proto files."
fi

${PROTOC} \
    --proto_path=${PROTO_PATH} \
    --cpp_out=${OUTPUT_DIR} \
    ${PROTOFILE_PATH}
echo "Proto files written"

${PROTOC} \
    --proto_path=${PROTO_PATH} \
    --grpc_out=${OUTPUT_DIR} \
    --plugin=${PLUGIN} \
    ${PROTOFILE_PATH}
echo "gRPC files written"

echo -n $(md5sum ${PROTOFILE_PATH}) > ${HASH_FILE}
echo "Hash stored"
