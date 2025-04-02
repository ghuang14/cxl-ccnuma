#!/bin/zsh

ROOT_DIR=$(pwd)/../
TRACE_DIR=$ROOT_DIR/../traces/bfs/

full_instructions=0
if [ $# -eq 1 ]; then
    full_instructions=$1
fi

simulation_instructions=250000000
warmup=0
cores=4
trace_file="champsim.trace"
output_file="${trace_file}_${cores}_${full_instructions}_${warmup}_${simulation_instructions}-test-monitor.log"

$ROOT_DIR/dev/build.sh
rm -rf $ROOT_DIR/dev/Log*
echo $(date) &> ${output_file}
# cmd="valgrind --leak-check=full --log-file=valgrind.log "
# cmd="heaptrack "
if [ $full_instructions -eq 1 ]; then
    cmd+="$ROOT_DIR/bin/champsim-test-monitor --warmup-instructions ${warmup}"
    for (( core_id=1; core_id<=cores; core_id++ )); do
        cmd+=" $TRACE_DIR/${trace_file}.${core_id}"
    done
    cmd+=" >> ${output_file} 2>&1"
    echo $cmd
    eval $cmd
else
    cmd+="$ROOT_DIR/bin/champsim-test-monitor --warmup-instructions ${warmup} --simulation-instructions ${simulation_instructions}"
    for (( core_id=1; core_id<=cores; core_id++ )); do
        cmd+=" $TRACE_DIR/${trace_file}.${core_id}"
    done
    cmd+=" >> ${output_file} 2>&1"
    echo $cmd
    eval $cmd
fi
echo $(date) >> ${output_file}