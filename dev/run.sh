#!/bin/zsh

ROOT_DIR=$(pwd)/../

echo $(date) &> init_thread_4_all.log
champsim --warmup-instructions 0 \
    $ROOT_DIR/tracer/pin/threads_init_trace.champsim \
    $ROOT_DIR/tracer/pin/threads_init_trace.champsim \
    $ROOT_DIR/tracer/pin/threads_init_trace.champsim \
    $ROOT_DIR/tracer/pin/threads_init_trace.champsim >> init_thread_4_all.log 2>&1
echo $(date) >> init_thread_4_all.log

echo $(date) &> thread_4_all.log
champsim --warmup-instructions 0 \
    $ROOT_DIR/tracer/pin/threads_trace.champsim \
    $ROOT_DIR/tracer/pin/threads_trace.champsim \
    $ROOT_DIR/tracer/pin/threads_trace.champsim \
    $ROOT_DIR/tracer/pin/threads_trace.champsim >> thread_4_all.log 2>&1
echo $(date) >> thread_4_all.log