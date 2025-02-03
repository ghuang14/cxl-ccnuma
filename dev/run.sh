#!/bin/zsh

ROOT_DIR=$(pwd)/../

full_instructions=0
if [ $# -eq 1 ]; then
    full_instructions=$1
fi

simulation_instructions=1000000
warmup=0
cores=4
trace_file="threads_trace"
output_file="${trace_file}_${cores}_${full_instructions}_${warmup}_${simulation_instructions}.log"

$ROOT_DIR/dev/build.sh
rm -rf $ROOT_DIR/dev/Log*
echo $(date) &> ${output_file}
if [ $full_instructions -eq 1 ]; then
    cmd="$ROOT_DIR/bin/champsim --warmup-instructions ${warmup} \
        $ROOT_DIR/tracer/pin/${trace_file}.champsim \
        $ROOT_DIR/tracer/pin/${trace_file}.champsim \
        $ROOT_DIR/tracer/pin/${trace_file}.champsim \
        $ROOT_DIR/tracer/pin/${trace_file}.champsim >> ${output_file} 2>&1"
    echo $cmd
    eval $cmd
else
    cmd="$ROOT_DIR/bin/champsim --warmup-instructions ${warmup} --simulation-instructions ${simulation_instructions} \
        $ROOT_DIR/tracer/pin/${trace_file}.champsim \
        $ROOT_DIR/tracer/pin/${trace_file}.champsim \
        $ROOT_DIR/tracer/pin/${trace_file}.champsim \
        $ROOT_DIR/tracer/pin/${trace_file}.champsim >> ${output_file} 2>&1"
    echo $cmd
    eval $cmd
fi
echo $(date) >> ${output_file}

# echo $(date) &> ${trace_file}_${cores}_${simulation_instructions}.log
# champsim --warmup-instructions 0 --simulation-instructions ${simulation_instructions} \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim \
#     $ROOT_DIR/tracer/pin/threads_trace.champsim >> thread_${cores}_${simulation_instructions}.log 2>&1
# echo $(date) >> thread_${cores}_${simulation_instructions}.log