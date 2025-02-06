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

#include "dram_builder.h"

#include <cmath>
#include <utility>

auto champsim::dram_builder::name(std::string name_) -> dram_builder&
{
  m_name = name_;
  return *this;
}

auto champsim::dram_builder::dbus_period(champsim::chrono::picoseconds dbus_period_) -> dram_builder&
{
  m_dbus_period = dbus_period_;
  return *this;
}

auto champsim::dram_builder::mc_period(champsim::chrono::picoseconds mc_period_) -> dram_builder&
{
  m_mc_period = mc_period_;
  return *this;
}

auto champsim::dram_builder::t_rp(std::size_t t_rp_) -> dram_builder&
{
  m_t_rp = t_rp_;
  return *this;
}

auto champsim::dram_builder::t_rcd(std::size_t t_rcd_) -> dram_builder&
{
  m_t_rcd = t_rcd_;
  return *this;
}

auto champsim::dram_builder::t_cas(std::size_t t_cas_) -> dram_builder&
{
  m_t_cas = t_cas_;
  return *this;
}

auto champsim::dram_builder::t_ras(std::size_t t_ras_) -> dram_builder&
{
  m_t_ras = t_ras_;
  return *this;
}

auto champsim::dram_builder::refresh_period(champsim::chrono::microseconds refresh_period_) -> dram_builder&
{
  m_refresh_period = refresh_period_;
  return *this;
}

auto champsim::dram_builder::upper_levels(std::vector<champsim::channel*>&& uls_) -> dram_builder&
{
  m_ul = std::move(uls_);
  return *this;
}

auto champsim::dram_builder::rq_size(std::size_t rq_size_) -> dram_builder&
{
  m_rq_size = rq_size_;
  return *this;
}

auto champsim::dram_builder::wq_size(std::size_t wq_size_) -> dram_builder&
{
  m_wq_size = wq_size_;
  return *this;
}

auto champsim::dram_builder::channels(std::size_t channels_) -> dram_builder&
{
  m_chans = channels_;
  return *this;
}

auto champsim::dram_builder::channel_width(champsim::data::bytes chan_width_) -> dram_builder&
{
  m_channel_width = chan_width_;
  return *this;
}

auto champsim::dram_builder::rows(std::size_t rows_) -> dram_builder&
{
  m_rows = rows_;
  return *this;
}

auto champsim::dram_builder::columns(std::size_t columns_) -> dram_builder&
{
  m_columns = columns_;
  return *this;
}

auto champsim::dram_builder::ranks(std::size_t ranks_) -> dram_builder&
{
  m_ranks = ranks_;
  return *this;
}

auto champsim::dram_builder::bankgroups(std::size_t bankgroups_) -> dram_builder&
{
  m_bankgroups = bankgroups_;
  return *this;
}

auto champsim::dram_builder::banks(std::size_t banks_) -> dram_builder&
{
  m_banks = banks_;
  return *this;
}

auto champsim::dram_builder::refreshes_per_period(std::size_t refreshes_per_period_) -> dram_builder&
{
  m_refreshes_per_period = refreshes_per_period_;
  return *this;
}
