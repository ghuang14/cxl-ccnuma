#!/bin/zsh

ROOT_DIR=$(pwd)/../
full_build=0


if [ $# -eq 1 ]; then
    full_build=$1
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

./config.sh wol2_champsim_config.json
make all -j$(nproc) &> output.log
