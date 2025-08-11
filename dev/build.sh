#!/bin/zsh

ROOT_DIR=$(pwd)/../
full_build=0
config=0


if [ $# -eq 1 ]; then
    if [ $1 -eq 1 ]; then
        config=1
    elif [ $1 -eq 2 ]; then
        full_build=2
    elif [ $1 -eq 3 ]; then
        full_build=1
    fi
fi
cd $ROOT_DIR

if [ $full_build -eq 1 ]; then
    git submodule update --init   
    vcpkg/bootstrap-vcpkg.sh
    vcpkg/vcpkg install
    rm -rf _configuration.mk absolute.options .csconfig
    make clean
elif [ $full_build -eq 2 ]; then
    rm -rf _configuration.mk absolute.options .csconfig
    make clean
fi

if [ $config -eq 1 ]; then
    rm -rf _configuration.mk absolute.options .csconfig
    ./config.sh proto/multi_node.json &> output.log
    # if output.log contains "error", print the error
    if [ "$(grep -c 'error' output.log)" -gt 0 ]; then
        echo "Error: config failed"
        exit 1
    else
        echo "Config success"
    fi
else
    ./config.sh proto/multi_node.json
    make all -j$(nproc) &> output.log
    # if output.log contains "error", print the error
    if [ "$(grep -c 'error' output.log)" -gt 0 ]; then
        echo "Error: build failed"
        exit 1
    else
        echo "Build success"
    fi
fi
