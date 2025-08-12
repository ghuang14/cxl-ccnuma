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

#include "vmem.h"

#include <cassert>
#include <fmt/core.h>

#include "champsim.h"
#include "dram_controller.h"
#include "logger.hpp"
#include "util/bits.h"

using namespace champsim::data::data_literals;

VirtualMemory::VirtualMemory(champsim::data::bytes page_table_page_size, std::size_t page_table_levels, champsim::chrono::clock::duration minor_penalty,
                             MEMORY_CONTROLLER& dram_, std::optional<uint64_t> randomization_seed_)
    : randomization_seed(randomization_seed_), dram(&dram_), minor_fault_penalty(minor_penalty), pt_levels(page_table_levels),
      pte_page_size(page_table_page_size),
      next_pte_pages(
          NUM_NODES,
          {champsim::dynamic_extent{champsim::data::bits{LOG2_PAGE_SIZE}, champsim::data::bits{champsim::lg2(PAGE_SIZE / pte_page_size.count())}}, 0})
{
  assert(pte_page_size > 1_kiB);
  assert(champsim::is_power_of_2(pte_page_size.count()));

  champsim::page_number last_vpage{
      champsim::lowest_address_for_size(champsim::data::bytes{PAGE_SIZE + champsim::ipow(pte_page_size.count(), static_cast<unsigned>(pt_levels))})};
  champsim::data::bits required_bits{LOG2_PAGE_SIZE + champsim::lg2(last_vpage.to<uint64_t>())};
  if (required_bits > champsim::address::bits) {
    fmt::print("[VMEM] WARNING: virtual memory configuration would require {} bits of addressing.\n", required_bits); // LCOV_EXCL_LINE
  }
  if (required_bits > champsim::data::bits{champsim::lg2(dram->size().count())}) {
    fmt::print("[VMEM] WARNING: physical memory size is smaller than virtual memory size.\n"); // LCOV_EXCL_LINE
  }
  populate_pages();
  shuffle_pages();
}

VirtualMemory::VirtualMemory(champsim::data::bytes page_table_page_size, std::size_t page_table_levels, champsim::chrono::clock::duration minor_penalty,
                             MEMORY_CONTROLLER& dram_)
    : VirtualMemory(page_table_page_size, page_table_levels, minor_penalty, dram_, {})
{
}

void VirtualMemory::initialize_dram_list(const std::vector<std::reference_wrapper<MEMORY_CONTROLLER>>& dram_list_)
{
  assert(dram_list_.size() >= 2);
  dram_list.resize(dram_list_.size() - 2);
  assert(dram_list.size() == dram_list_.size() - 2);
  auto count = 0;
  for (uint32_t i = 0; i < dram_list_.size(); i++) {
    if (dram_list_[i].get().name().find("node") != std::string::npos) {
      auto node_id = std::stoi(dram_list_[i].get().name().substr(4, dram_list_[i].get().name().find("_") - 4));
      dram_list[node_id] = &(dram_list_[i].get());
      count++;
    }
  }
  assert(count == dram_list.size());

  for (uint32_t i = 0; i < dram_list.size(); i++) {
    populate_pages(i);
    shuffle_pages(i);
  }
}

void VirtualMemory::populate_pages(uint32_t dram_id)
{
  auto* dram = dram_id == -1 ? this->dram : dram_list[dram_id];
  auto& ppage_free_list = dram_id == -1 ? this->ppage_free_list : this->ppage_local_free_lists[dram_id];
  auto base_ppage_offset = dram_id == -1 ? 0 : (dram->size() / PAGE_SIZE).count();
  for (uint32_t i = 0; i < dram_id; i++) {
    base_ppage_offset += (dram_list[i]->size() / PAGE_SIZE).count();
  }

  assert(dram->size() > 1_MiB);
  ppage_free_list.resize(((dram->size() - 1_MiB) / PAGE_SIZE).count());
  assert(ppage_free_list.size() != 0);
  champsim::page_number base_address =
      champsim::page_number{champsim::lowest_address_for_size(std::max<champsim::data::mebibytes>(champsim::data::bytes{PAGE_SIZE}, 1_MiB))};
  base_address += base_ppage_offset;
  for (auto it = ppage_free_list.begin(); it != ppage_free_list.end(); it++) {
    *it = base_address;
    base_address++;
  }
}

void VirtualMemory::shuffle_pages(uint32_t dram_id)
{
  auto& ppage_free_list = dram_id == -1 ? this->ppage_free_list : this->ppage_local_free_lists[dram_id];
  if (randomization_seed.has_value())
    std::shuffle(ppage_free_list.begin(), ppage_free_list.end(), std::mt19937_64{randomization_seed.value()});
}

champsim::dynamic_extent VirtualMemory::extent(std::size_t level) const
{
  const champsim::data::bits lower{LOG2_PAGE_SIZE + champsim::lg2(pte_page_size.count()) * (level - 1)};
  const auto size = static_cast<std::size_t>(champsim::lg2(pte_page_size.count()));
  return champsim::dynamic_extent{lower, size};
}

champsim::data::bits VirtualMemory::shamt(std::size_t level) const { return extent(level).lower; }

uint64_t VirtualMemory::get_offset(champsim::address vaddr, std::size_t level) const { return champsim::address_slice{extent(level), vaddr}.to<uint64_t>(); }

uint64_t VirtualMemory::get_offset(champsim::page_number vaddr, std::size_t level) const { return get_offset(champsim::address{vaddr}, level); }

champsim::page_number VirtualMemory::ppage_front(uint32_t dram_id) const
{
  assert(available_ppages(dram_id) > 0);
  return dram_id == -1 ? (ppage_free_list.front()) : (ppage_local_free_lists[dram_id].front());
}

void VirtualMemory::ppage_pop(uint32_t dram_id)
{
  if (dram_id == -1) {
    ppage_free_list.pop_front();
  } else {
    ppage_local_free_lists[dram_id].pop_front();
  }
  if (available_ppages(dram_id) == 0) {
    fmt::print("[VMEM] WARNING: Out of physical memory, freeing ppages\n");
    populate_pages(dram_id);
    shuffle_pages(dram_id);
  }
}

std::size_t VirtualMemory::available_ppages(uint32_t dram_id) const
{
  return dram_id == -1 ? (ppage_free_list.size()) : (ppage_local_free_lists[dram_id].size());
}

int32_t VirtualMemory::get_allocation_node_id(uint32_t cpu_num) const { return std::rand() % (dram_list.size() + 1) - 1; }

int32_t VirtualMemory::get_belong_node_id(uint32_t cpu_num) const { return cpu_num / (NUM_CPUS / NUM_NODES); }

std::pair<champsim::page_number, champsim::chrono::clock::duration> VirtualMemory::va_to_pa([[maybe_unused]] uint32_t cpu_num, champsim::page_number vaddr)
{
  auto rand_node_id = get_allocation_node_id(cpu_num);
  auto [ppage, fault] = vpage_to_ppage_map.try_emplace(champsim::page_number{vaddr}, ppage_front(rand_node_id));

  // this vpage doesn't yet have a ppage mapping
  if (fault) {
    ppage_pop(rand_node_id);
  }

  auto penalty = fault ? minor_fault_penalty : champsim::chrono::clock::duration::zero();

  if constexpr (champsim::debug_print) {
    fmt::print("[VMEM] {} paddr: {} vpage: {} fault: {}\n", __func__, ppage->second, champsim::page_number{vaddr}, fault);
  }

  return std::pair{ppage->second, penalty};
}

std::pair<champsim::address, champsim::chrono::clock::duration> VirtualMemory::get_pte_pa([[maybe_unused]] uint32_t cpu_num, champsim::page_number vaddr,
                                                                                          std::size_t level)
{
  auto belong_node_id = get_belong_node_id(cpu_num);
  if (champsim::page_offset{next_pte_pages[belong_node_id]} == champsim::page_offset{0}) {
    for (uint32_t i = 0; i < NUM_NODES; i++) {
      CHAMPSIM_ASSERT(champsim::page_offset{next_pte_pages[i]} == champsim::page_offset{0}, "page table not matched:", i, belong_node_id);
      active_pte_pages[i] = ppage_front(i);
      ppage_pop(i);
    }
  }

  champsim::dynamic_extent pte_table_entry_extent{champsim::address::bits, shamt(level)};
  auto [ppage, fault] = page_table.try_emplace({belong_node_id, level, champsim::address_slice{pte_table_entry_extent, vaddr}},
                                               champsim::splice(active_pte_pages[belong_node_id], next_pte_pages[belong_node_id]));

  // this PTE doesn't yet have a mapping
  if (fault) {
    next_pte_pages[belong_node_id]++;
    for (uint32_t i = 0; i < NUM_NODES; i++) {
      if (i != belong_node_id) {
        auto [ppage, fault] = page_table.try_emplace({i, level, champsim::address_slice{pte_table_entry_extent, vaddr}},
                                                     champsim::splice(active_pte_pages[i], next_pte_pages[i]));
        CHAMPSIM_ASSERT(fault, "page table not matched:", i, belong_node_id);
        next_pte_pages[i]++;
      }
    }
  }

  auto offset = get_offset(vaddr, level);
  champsim::address paddr{
      champsim::splice(ppage->second, champsim::address_slice{champsim::dynamic_extent{champsim::data::bits{champsim::lg2(pte_entry::byte_multiple)},
                                                                                       static_cast<std::size_t>(champsim::lg2(pte_page_size.count()))},
                                                              offset})};
  if constexpr (champsim::debug_print) {
    fmt::print("[VMEM] {} paddr: {} vaddr: {} pt_page_offset: {} translation_level: {} fault: {}\n", __func__, paddr, vaddr, offset, level, fault);
  }

  auto penalty = minor_fault_penalty;
  if (!fault) {
    penalty = champsim::chrono::clock::duration::zero();
  }

  return {paddr, penalty};
}
