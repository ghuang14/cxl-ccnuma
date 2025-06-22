#include <iostream>
#include <mutex>
#include <random>
#include <thread>
#include <vector>

const int NUM_OPERATIONS = 10000;
const int ARRAY_SIZE = 1000000;

std::vector<int> shared_array(ARRAY_SIZE, 0);
std::mutex mtx;

void thread_func(int thread_id)
{
  uint64_t dummyval = 0;
  __asm__ __volatile__("xchg %%rbx, %%rbx;" ::"b"((uint64_t)(&dummyval)), "c"((uint64_t)0xEE));
  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_int_distribution<int> index_dist(0, ARRAY_SIZE - 1);
  std::uniform_int_distribution<int> value_dist(0, 100);

  for (int i = 0; i < NUM_OPERATIONS; ++i) {
    int idx = index_dist(gen);
    int val = value_dist(gen);

    shared_array[idx] = val;          // 写操作
    int read_val = shared_array[idx]; // 读操作
    read_val = read_val + val;
  }
  __asm__ __volatile__("xchg %%rbx, %%rbx;" ::"b"((uint64_t)(&dummyval)), "c"((uint64_t)0xFF));
}

int main()
{
  cpu_set_t mask;
  CPU_ZERO(&mask);
  if (sched_getaffinity(0, sizeof(mask), &mask) == -1) {
    perror("sched_getaffinity");
    return 1;
  }

  int available_cores = 0;
  for (int i = 0; i < CPU_SETSIZE; ++i) {
    if (CPU_ISSET(i, &mask)) {
      ++available_cores;
    }
  }
  std::cout << "Number of threads: " << available_cores << std::endl;
  std::vector<std::thread> threads;

  for (int i = 0; i < available_cores; ++i) {
    threads.emplace_back(thread_func, i);
  }

  for (auto& t : threads) {
    t.join();
  }

  std::cout << "Test completed." << std::endl;
  return 0;
}
