/*
 *    Copyright 2023 The ChampSim Contributors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*! @file
 *  This is an example of the PIN tool that demonstrates some basic PIN APIs
 *  and could serve as the starting point for developing your first PIN tool
 */

#include <fstream>
#include <iostream>
#include <stdlib.h>
#include <string.h>
#include <string>

#include "../../inc/trace_instruction.h"
#include "pin.H"

using trace_instr_format_t = input_instr;
struct ThreadData {
  std::ofstream* outfile;          // 每个线程自己的输出文件
  trace_instr_format_t curr_instr; // 每个线程的当前指令数据
  UINT64 instrCount;               // 该线程已经处理的指令数
};

/* ================================================================== */
// Global variables
/* ================================================================== */

UINT64 instrCount = 0;

std::ofstream outfile;

// trace_instr_format_t curr_instr;
TLS_KEY tls_key;

/* ===================================================================== */
// Command line switches
/* ===================================================================== */
KNOB<std::string> KnobOutputFile(KNOB_MODE_WRITEONCE, "pintool", "o", "champsim.trace", "specify file name for Champsim tracer output");

KNOB<UINT64> KnobSkipInstructions(KNOB_MODE_WRITEONCE, "pintool", "s", "0", "How many instructions to skip before tracing begins");

KNOB<UINT64> KnobTraceInstructions(KNOB_MODE_WRITEONCE, "pintool", "t", "1000000", "How many instructions to trace");

/* ===================================================================== */
// Utilities
/* ===================================================================== */

/*!
 *  Print out help message.
 */
INT32 Usage()
{
  std::cerr << "This tool creates a register and memory access trace" << std::endl
            << "Specify the output trace file with -o" << std::endl
            << "Specify the number of instructions to skip before tracing with -s" << std::endl
            << "Specify the number of instructions to trace with -t" << std::endl
            << std::endl;

  std::cerr << KNOB_BASE::StringKnobSummary() << std::endl;

  return -1;
}

VOID ThreadStart(THREADID threadid, CONTEXT* ctxt, INT32 flags, VOID* v)
{
  ThreadData* tdata = new ThreadData;
  // 构造文件名，如 "champsim.trace.3" 表示线程 3 的 dump 文件
  std::stringstream ss;
  ss << KnobOutputFile.Value() << "." << threadid;
  tdata->outfile = new std::ofstream(ss.str().c_str(), std::ios::binary | std::ios::trunc);
  if (!tdata->outfile->is_open()) {
    std::cerr << "Error: cannot open dump file " << ss.str() << " for thread " << threadid << std::endl;
    exit(1);
  }
  tdata->instrCount = 0;
  // 输出调试信息
  std::cout << "Thread " << threadid << " started. Dump file: " << ss.str() << std::endl;
  PIN_SetThreadData(tls_key, tdata, threadid);
}

VOID ThreadFini(THREADID threadid, const CONTEXT* ctxt, INT32 code, VOID* v)
{
  ThreadData* tdata = static_cast<ThreadData*>(PIN_GetThreadData(tls_key, threadid));
  if (tdata) {
    if (tdata->outfile) {
      tdata->outfile->close();
      delete tdata->outfile;
    }
    // 输出调试信息
    std::cout << "Thread " << threadid << " finished. Total instructions processed: " << tdata->instrCount << std::endl;
    delete tdata;
  }
}

void WriteToSourceMemory(THREADID tid, UINT32 memOp, ADDRINT memEA)
{
  ThreadData* tdata = static_cast<ThreadData*>(PIN_GetThreadData(tls_key, tid));
  if (tdata) {
    unsigned long long int* begin = tdata->curr_instr.source_memory;
    unsigned long long int* end = tdata->curr_instr.source_memory + NUM_INSTR_SOURCES;
    auto set_end = std::find(begin, end, 0);
    auto found = std::find(begin, set_end, memEA);
    if (found != end)
      *found = memEA;
  }
}

void WriteToDestinationMemory(THREADID tid, UINT32 memOp, ADDRINT memEA)
{
  ThreadData* tdata = static_cast<ThreadData*>(PIN_GetThreadData(tls_key, tid));
  if (tdata) {
    unsigned long long int* begin = tdata->curr_instr.destination_memory;
    unsigned long long int* end = tdata->curr_instr.destination_memory + NUM_INSTR_DESTINATIONS;
    auto set_end = std::find(begin, end, 0);
    auto found = std::find(begin, set_end, memEA);
    if (found != end)
      *found = memEA;
  }
}

void WriteToSourceRegister(THREADID tid, UINT32 regNum)
{
  ThreadData* tdata = static_cast<ThreadData*>(PIN_GetThreadData(tls_key, tid));
  if (tdata) {
    unsigned char* begin = tdata->curr_instr.source_registers;
    unsigned char* end = tdata->curr_instr.source_registers + NUM_INSTR_SOURCES;
    auto set_end = std::find(begin, end, 0);
    auto found = std::find(begin, set_end, static_cast<unsigned char>(regNum));
    if (found != end)
      *found = static_cast<unsigned char>(regNum);
  }
}

void WriteToDestinationRegister(THREADID tid, UINT32 regNum)
{
  ThreadData* tdata = static_cast<ThreadData*>(PIN_GetThreadData(tls_key, tid));
  if (tdata) {
    unsigned char* begin = tdata->curr_instr.destination_registers;
    unsigned char* end = tdata->curr_instr.destination_registers + NUM_INSTR_DESTINATIONS;
    auto set_end = std::find(begin, end, 0);
    auto found = std::find(begin, set_end, static_cast<unsigned char>(regNum));
    if (found != end)
      *found = static_cast<unsigned char>(regNum);
  }
}

/* ===================================================================== */
// Analysis routines
/* ===================================================================== */

void ResetCurrentInstruction(VOID* ip, THREADID tid)
{
  ThreadData* tdata = static_cast<ThreadData*>(PIN_GetThreadData(tls_key, tid));
  if (tdata) {
    tdata->curr_instr = {}; // 重置结构体
    tdata->curr_instr.ip = reinterpret_cast<unsigned long long>(ip);
  }
}

BOOL ShouldWrite(THREADID tid)
{
  ThreadData* tdata = static_cast<ThreadData*>(PIN_GetThreadData(tls_key, tid));
  if (tdata) {
    tdata->instrCount++;
    std::cout << "Thread " << tid << " instruction count: " << tdata->instrCount << std::endl;
    return (tdata->instrCount > KnobSkipInstructions.Value()) && (tdata->instrCount <= (KnobTraceInstructions.Value() + KnobSkipInstructions.Value()));
  }
  return FALSE;
}

void WriteCurrentInstruction(THREADID tid)
{
  ThreadData* tdata = static_cast<ThreadData*>(PIN_GetThreadData(tls_key, tid));
  if (tdata && tdata->outfile) {
    char buf[sizeof(trace_instr_format_t)];
    std::memcpy(buf, &tdata->curr_instr, sizeof(trace_instr_format_t));
    std::cout << "Thread " << tid << " writing instruction to file" << buf[1] << std::endl;
    std::cout.flush();
    tdata->outfile->write(buf, sizeof(trace_instr_format_t));
  }
}

void BranchOrNot(UINT32 taken, THREADID tid)
{
  ThreadData* tdata = static_cast<ThreadData*>(PIN_GetThreadData(tls_key, tid));
  if (tdata) {
    tdata->curr_instr.is_branch = 1;
    tdata->curr_instr.branch_taken = taken;
  }
}

template <typename T>
void WriteToSet(T* begin, T* end, UINT32 r)
{
  auto set_end = std::find(begin, end, 0);
  auto found_reg = std::find(begin, set_end, r); // check to see if this register is already in the list
  *found_reg = r;
}

/* ===================================================================== */
// Instrumentation callbacks
/* ===================================================================== */

// Is called for every instruction and instruments reads and writes
VOID Instruction(INS ins, VOID* v)
{
  // 在指令开始前重置当前指令数据（传入 ip 和 thread id）
  INS_InsertCall(ins, IPOINT_BEFORE, (AFUNPTR)ResetCurrentInstruction, IARG_INST_PTR, IARG_THREAD_ID, IARG_END);

  // 对分支指令进行处理
  if (INS_IsBranch(ins))
    INS_InsertCall(ins, IPOINT_BEFORE, (AFUNPTR)BranchOrNot, IARG_BRANCH_TAKEN, IARG_THREAD_ID, IARG_END);

  // 处理寄存器读操作
  UINT32 readRegCount = INS_MaxNumRRegs(ins);
  for (UINT32 i = 0; i < readRegCount; i++) {
    UINT32 regNum = INS_RegR(ins, i);
    INS_InsertCall(ins, IPOINT_BEFORE, (AFUNPTR)WriteToSourceRegister, IARG_THREAD_ID, IARG_UINT32, regNum, IARG_END);
  }

  // 处理寄存器写操作
  UINT32 writeRegCount = INS_MaxNumWRegs(ins);
  for (UINT32 i = 0; i < writeRegCount; i++) {
    UINT32 regNum = INS_RegW(ins, i);
    INS_InsertCall(ins, IPOINT_BEFORE, (AFUNPTR)WriteToDestinationRegister, IARG_THREAD_ID, IARG_UINT32, regNum, IARG_END);
  }

  // 处理内存操作（读和写）
  UINT32 memOperands = INS_MemoryOperandCount(ins);
  for (UINT32 memOp = 0; memOp < memOperands; memOp++) {
    std::cout << "Thread " << IARG_THREAD_ID << " Memory operand " << memOp << " of instruction at " << INS_Address(ins) << " is "
              << (INS_MemoryOperandIsRead(ins, memOp) ? "read" : "write");
    if (INS_MemoryOperandIsRead(ins, memOp))
      INS_InsertCall(ins, IPOINT_BEFORE, (AFUNPTR)WriteToSourceMemory, IARG_THREAD_ID, IARG_UINT32, memOp, IARG_MEMORYOP_EA, memOp, IARG_END);
    if (INS_MemoryOperandIsWritten(ins, memOp))
      INS_InsertCall(ins, IPOINT_BEFORE, (AFUNPTR)WriteToDestinationMemory, IARG_THREAD_ID, IARG_UINT32, memOp, IARG_MEMORYOP_EA, memOp, IARG_END);
  }

  // 条件判断是否写入该指令的信息
  INS_InsertIfCall(ins, IPOINT_BEFORE, (AFUNPTR)ShouldWrite, IARG_THREAD_ID, IARG_END);
  INS_InsertThenCall(ins, IPOINT_BEFORE, (AFUNPTR)WriteCurrentInstruction, IARG_THREAD_ID, IARG_END);
}

/*!
 * Print out analysis results.
 * This function is called when the application exits.
 * @param[in]   code            exit code of the application
 * @param[in]   v               value specified by the tool in the
 *                              PIN_AddFiniFunction function call
 */
VOID Fini(INT32 code, VOID* v) { outfile.close(); }

/*!
 * The main procedure of the tool.
 * This function is called when the application image is loaded but not yet started.
 * @param[in]   argc            total number of elements in the argv array
 * @param[in]   argv            array of command line arguments,
 *                              including pin -t <toolname> -- ...
 */
int main(int argc, char* argv[])
{
  // Initialize PIN library. Print help message if -h(elp) is specified
  // in the command line or the command line is invalid
  if (PIN_Init(argc, argv))
    return Usage();

  outfile.open(KnobOutputFile.Value().c_str(), std::ios_base::binary | std::ios_base::trunc);
  if (!outfile) {
    std::cout << "Couldn't open output trace file. Exiting." << std::endl;
    exit(1);
  }

  // Register function to be called to instrument instructions
  INS_AddInstrumentFunction(Instruction, 0);
  // Register function to be called when the application exits
  // PIN_AddFiniFunction(Fini, 0);
  PIN_AddThreadStartFunction(ThreadStart, 0);
  PIN_AddThreadFiniFunction(ThreadFini, 0);

  // Start the program, never returns
  PIN_StartProgram();

  return 0;
}
