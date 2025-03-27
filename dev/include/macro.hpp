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

#define _name(node, name) ((((name).find("cpu") != std::string::npos) ? "node" + std::to_string(node) + "_" : "") + (name))
#define _recv "[recv]"
#define _send "[send]"
#define _req "[req]"
#define _resp "[resp]"
#define _hit "[hit]"
#define _miss "[miss]"
#define _vaddress(packet, offset) ((packet).address.slice_upper((offset)))
#define _paddress(packet) ((packet).address)
#define _cache_state(state) (cache_block_state_names.at(champsim::to_underlying((state).state_)))
#define _request_name(type) (request_state_names.at(champsim::to_underlying((type).type_)))
#define _response_name(type) (response_state_names.at(champsim::to_underlying((type).type_)))

// clang-format off
#define FORMAT_LOG(...) SingletonV2::SingletonV2<LocalLogger::LocalLogger>::Instance().output_to_string(std::this_thread::get_id(), __FILE__, __LINE__, __FUNCTION__, __VA_ARGS__)

#define LOG(...) // SingletonV2::SingletonV2<LocalLogger::LocalLogger>::Instance().output(std::this_thread::get_id(), __FILE__, __LINE__, __FUNCTION__, __VA_ARGS__);

#define LOG_CERR(...) SingletonV2::SingletonV2<LocalLogger::LocalLogger>::Instance().output2cerr(std::this_thread::get_id(), __FILE__, __LINE__, __FUNCTION__, __VA_ARGS__);

#define LOG_CERR_WOTIME(...) SingletonV2::SingletonV2<LocalLogger::LocalLogger>::Instance().output2cerrwo(std::this_thread::get_id(), __FILE__, __LINE__, __FUNCTION__, __VA_ARGS__);

#define CHAMPSIM_ASSERT(expr, ...)                                  \
  do {                                                              \
    if (!(expr)) {                                                  \
      LOG_CERR("assert " #expr " failed, err msg:", ##__VA_ARGS__); \
      assert(false);                                                \
    }                                                               \
  } while (0)
// clang-format on