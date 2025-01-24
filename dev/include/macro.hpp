#pragma once
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <unistd.h>
#include <utility>

namespace Noncopyable
{
class Noncopyable
{
public:
  Noncopyable() = default;
  virtual ~Noncopyable() = default;

  Noncopyable(const Noncopyable&) = delete;
  Noncopyable(Noncopyable&&) = delete;
  auto operator=(const Noncopyable&) noexcept -> Noncopyable& = delete;
  auto operator=(Noncopyable&&) noexcept -> Noncopyable& = delete;
};
} // namespace Noncopyable

namespace SingletonV2
{
template <class T>
class SingletonV2 : public Noncopyable::Noncopyable
{
protected:
  SingletonV2() = default;
  ~SingletonV2() override = default;

public:
  static auto Instance() -> T&
  {
    static T instance;
    return instance;
  }
};
} // namespace SingletonV2

// clang-format off
#define LOG(...) SingletonV2::SingletonV2<LocalLogger::LocalLogger>::Instance().output(std::this_thread::get_id(), __FILE__, __LINE__, __FUNCTION__, __VA_ARGS__);

#define LOG_CERR(...) SingletonV2::SingletonV2<LocalLogger::LocalLogger>::Instance().output2cerr(std::this_thread::get_id(), __FILE__, __LINE__, __FUNCTION__, __VA_ARGS__);

#define CHAMPSIM_ASSERT(expr, ...) do {                        \
    if (!(expr)) {                                             \
      LOG("assert " #expr " failed, err msg:", ##__VA_ARGS__); \
      assert(false);                                           \
    }                                                          \
  } while (0)
// clang-format on