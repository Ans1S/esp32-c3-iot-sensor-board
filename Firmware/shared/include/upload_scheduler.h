#pragma once

#include <algorithm>
#include <stddef.h>
#include <stdint.h>

namespace lil {

// The owner serializes these operations. No allocation, I/O, or waiting occurs
// while accessing the scheduler; the HTTPS request runs after take() returns.
template <typename Job, size_t Capacity>
class UploadScheduler {
 public:
  static constexpr uint32_t kIntervalMs = 15000;
  static constexpr uint32_t kLifetimeMs = 24UL * 60UL * 60UL * 1000UL;
  struct Entry {
    Job job{};
    uint64_t order = 0;
    uint32_t bornMs = 0;
    uint32_t retryStartedMs = 0;
    uint8_t attempts = 0;
  };

  void push(const Job& job, uint32_t now) {
    static_assert(Capacity > 0);
    if (count_ == Capacity) {
      erase(0);
      ++dropped_;
    }
    Entry& entry = entries_[count_++];
    entry.job = job;
    entry.order = ++order_;
    entry.bornMs = now;
    entry.retryStartedMs = 0;
    entry.attempts = 0;
  }

  void expire(uint32_t now) {
    pruneRates(now);
    size_t retained = 0;
    for (size_t i = 0; i < count_; ++i) {
      if (now - entries_[i].bornMs >= kLifetimeMs) continue;
      if (retained != i) entries_[retained] = entries_[i];
      ++retained;
    }
    dropped_ += count_ - retained;
    count_ = retained;
  }

  // When no job can run, report the first time a queued job can become
  // eligible or expire. A newly queued job can always interrupt that wait.
  bool take(uint32_t now, Entry& output, uint32_t* waitMs = nullptr) {
    expire(now);
    uint32_t nextWait = UINT32_MAX;
    for (size_t i = 0; i < count_; ++i) {
      const Entry& candidate = entries_[i];
      nextWait = std::min(nextWait, kLifetimeMs - (now - candidate.bornMs));
      size_t earlier = 0;
      while (earlier < i && entries_[earlier].job.channelId != candidate.job.channelId) ++earlier;
      if (earlier != i) continue;
      const uint32_t retryWait = remaining(now - candidate.retryStartedMs, candidate.attempts * kIntervalMs);
      const uint32_t wait = std::max(retryWait, channelWait(candidate.job.channelId, now));
      if (wait != 0) {
        nextWait = std::min(nextWait, wait);
        continue;
      }
      output = candidate;
      erase(i);
      if (waitMs) *waitMs = 0;
      return true;
    }
    if (waitMs) *waitMs = nextWait;
    return false;
  }

  void complete(const Entry& entry, uint32_t now, bool success, bool retryable,
                bool recordChannelRate = true) {
    pruneRates(now);
    if (recordChannelRate && entry.job.channelId != 0) {
      size_t slot = 0;
      while (slot < rateCount_ && rates_[slot].channel != entry.job.channelId) ++slot;
      // take() reserves an eligible channel; only one request may be in flight.
      if (slot == Capacity) { ++dropped_; return; }
      if (slot == rateCount_) ++rateCount_;
      rates_[slot] = Rate{entry.job.channelId, now};
    }
    if (success) return;
    if (!retryable || entry.attempts >= 2 || now - entry.bornMs >= kLifetimeMs) {
      if (recordChannelRate) ++dropped_;
      return;
    }
    insertRetry(entry, now);
  }

  uint32_t dropped() const { return dropped_; }
  size_t size() const { return count_; }

 private:
  struct Rate { uint32_t channel = 0; uint32_t finishedMs = 0; };
  void pruneRates(uint32_t now) {
    // Keep active channels dense. Rate slots have no ordering requirement.
    size_t i = 0;
    while (i < rateCount_) {
      if (now - rates_[i].finishedMs >= kIntervalMs) rates_[i] = rates_[--rateCount_];
      else ++i;
    }
  }
  static uint32_t remaining(uint32_t elapsed, uint32_t duration) {
    return elapsed < duration ? duration - elapsed : 0;
  }
  uint32_t channelWait(uint32_t channel, uint32_t now) const {
    if (channel == 0) return 0;
    // expire() pruned expired rates at this same timestamp.
    uint32_t slotWait = kIntervalMs;
    for (size_t i = 0; i < rateCount_; ++i) {
      const auto& rate = rates_[i];
      const uint32_t wait = kIntervalMs - (now - rate.finishedMs);
      if (rate.channel == channel) return wait;
      if (rateCount_ == Capacity) slotWait = std::min(slotWait, wait);
    }
    return rateCount_ == Capacity ? slotWait : 0;
  }
  void erase(size_t index) {
    std::copy(entries_ + index + 1, entries_ + count_, entries_ + index);
    --count_;
  }
  void insertRetry(const Entry& entry, uint32_t now) {
    size_t i = count_;
    while (i && entries_[i - 1].order > entry.order) --i;
    if (count_ == Capacity) {
      ++dropped_;
      if (!i) return;
      // Evict the oldest and shift only the prefix preceding this retry.
      std::copy(entries_ + 1, entries_ + i, entries_);
      --i;
    } else {
      std::copy_backward(entries_ + i, entries_ + count_, entries_ + count_ + 1);
      ++count_;
    }
    entries_[i] = entry;
    ++entries_[i].attempts;
    entries_[i].retryStartedMs = now;
  }
  Entry entries_[Capacity]{};
  Rate rates_[Capacity]{};
  size_t count_ = 0, rateCount_ = 0;
  uint64_t order_ = 0;
  uint32_t dropped_ = 0;
};
}  // namespace lil
