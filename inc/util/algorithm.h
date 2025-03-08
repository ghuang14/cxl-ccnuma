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

#ifndef UTIL_ALGORITHM_H
#define UTIL_ALGORITHM_H

#include <algorithm>

#include "bandwidth.h"
#include "util/span.h"

namespace champsim
{
template <typename InputIt, typename OutputIt, typename F>
auto extract_if(InputIt begin, InputIt end, OutputIt d_begin, F func)
{
  begin = std::find_if(begin, end, func);
  for (auto i = begin; i != end; ++i) {
    if (func(*i)) {
      *d_begin++ = std::move(*i);
    } else {
      *begin++ = std::move(*i);
    }
  }
  return std::pair{begin, d_begin};
}

template <typename R, typename Output, typename F, typename G>
long int transform_while_n(R& queue, Output out, bandwidth sz, F&& test_func, G&& transform_func)
{
  auto [begin, end] = champsim::get_span_p(std::begin(queue), std::end(queue), sz, std::forward<F>(test_func));
  auto retval = std::distance(begin, end);
  std::transform(begin, end, out, std::forward<G>(transform_func));
  queue.erase(begin, end);
  return retval;
}

template <typename Iter, typename F>
Iter proceed_until_n(Iter begin, Iter end, bandwidth sz, F&& test_func)
{
  Iter proceed_begin = begin;
  Iter proceed_end = begin;
  for (; proceed_end != end && sz.has_remaining(); proceed_end++) {
    if (test_func(*proceed_end)) {
      sz.consume(1);
      std::rotate(proceed_begin++, proceed_end, std::next(proceed_end));
    }
  }
  return proceed_begin;
}

} // namespace champsim

#endif
