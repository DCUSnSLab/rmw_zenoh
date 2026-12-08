// Copyright 2024 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef DETAIL__RMW_WAIT_SET_DATA_HPP_
#define DETAIL__RMW_WAIT_SET_DATA_HPP_

#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <vector>

#include "rmw/rmw.h"

namespace rmw_zenoh_cpp
{

struct rmw_wait_set_data_t
{
  // The combination of condition_variable, condition_mutex, and triggered are used to make sure
  // there isn't a race in rmw_wait().  That could happen because of the following sequence:
  //
  // 1. Without taking a lock, rmw_wait() checks if any of the entities in the wait_set are ready,
  //    and if not attaches the condition_variable to it.
  // 2. It then takes the lock, and sleeps on the condition_variable.
  //
  // However, doing step 1 takes time, and checks in a particular order: guard_conditions, events,
  // subscriptions, services, clients. The race could happen because a subscription may come in
  // subscriptions have been checked in the above list (while services and clients are being
  // checked). In that case, rmw_wait() will unnecessarily go to sleep on the condition_variable,
  // even though something is ready. This increases the latency.
  //
  // To solve the issue, rmw_wait() still does all of the checking and attaching unlocked. However,
  // the "notify" method of each entity takes the condition_mutex lock, and in addition to kicking
  // the condition_variable it sets "triggered" in this structure to "true". Then after rmw_wait()
  // has finished attaching, it takes the lock and sets a predicate on the condition_variable so
  // that it will quit if wait_set_data->triggered is true. Thus, if one of the entities became
  // ready after we checked, the condition_variable will notice it and not go to sleep.
  //
  // This also deals with "spurious" wakeups, where the condition_variable was woken up even though
  // nothing in this wait_set became ready.

  std::condition_variable condition_variable;
  std::mutex condition_mutex;

  bool triggered{false};

  rmw_context_t * context;
};

/// The wait sets an entity is attached to.
/// rmw_wait() attaches and detaches every entity on each call, so this keeps its capacity
/// instead of allocating a node per attach. An entity is usually in one wait set.
class WaitSetDataList
{
public:
  using const_iterator = std::vector<rmw_wait_set_data_t *>::const_iterator;

  void insert(rmw_wait_set_data_t * wait_set_data)
  {
    if (std::find(list_.begin(), list_.end(), wait_set_data) == list_.end()) {
      list_.push_back(wait_set_data);
    }
  }

  void erase(rmw_wait_set_data_t * wait_set_data)
  {
    auto it = std::find(list_.begin(), list_.end(), wait_set_data);
    if (it != list_.end()) {
      *it = list_.back();
      list_.pop_back();
    }
  }

  const_iterator begin() const {return list_.begin();}
  const_iterator end() const {return list_.end();}

private:
  std::vector<rmw_wait_set_data_t *> list_;
};
}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__RMW_WAIT_SET_DATA_HPP_
