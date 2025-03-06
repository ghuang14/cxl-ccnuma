#include <iostream>
#include <mutex>
#include <random>
#include <thread>
#include <vector>

const int NUM_THREADS = 8;
const int NUM_OPERATIONS = 10000;
const int ARRAY_SIZE = 1000;

std::vector<int> shared_array(ARRAY_SIZE, 0);
std::mutex mtx;

void thread_func(int thread_id)
{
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
}

int main()
{
  std::vector<std::thread> threads;

  for (int i = 0; i < NUM_THREADS; ++i) {
    threads.emplace_back(thread_func, i);
  }

  for (auto& t : threads) {
    t.join();
  }

  std::cout << "Test completed." << std::endl;
  return 0;
}
