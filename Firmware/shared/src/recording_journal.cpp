#include "recording_journal.h"
#if defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

namespace lil::recording {
namespace {
constexpr uint32_t kMagic = 0x52454331;
bool erased(const void* data, size_t count) {
  const auto* bytes = static_cast<const uint8_t*>(data);
  size_t i = 0;
  for (; i + 4 <= count; i += 4) {
    uint32_t word;
    memcpy(&word, bytes + i, sizeof(word));
    if (word != 0xFFFFFFFFUL) return false;
  }
  for (; i < count; ++i) if (bytes[i] != 0xFF) return false;
  return true;
}
constexpr uint8_t slotsForWidth(size_t payloadBytes, size_t width) {
  // Valid record widths are always 32, 64 or 128 bytes.
  return width == 32 ? static_cast<uint8_t>(payloadBytes / 32) :
         width == 64 ? static_cast<uint8_t>(payloadBytes / 64) :
                       static_cast<uint8_t>(payloadBytes / 128);
}
constexpr size_t batchCapacityForWidth(size_t batchBytes, size_t width) {
  return width == 32 ? batchBytes / 32 :
         width == 64 ? batchBytes / 64 : batchBytes / 128;
}
bool bit(const uint8_t* bits, uint8_t slot) { return bits[slot / 8] & (1U << (slot % 8)); }
bool pageFullyAcknowledged(const uint8_t* committed, const uint8_t* acknowledged, uint8_t slots) {
  const unsigned fullBytes = slots / 8;
  for (unsigned i = 0; i < fullBytes; ++i) {
    if (committed[i] | acknowledged[i]) return false;
  }
  const unsigned remaining = slots % 8;
  return !remaining ||
         !((committed[fullBytes] | acknowledged[fullBytes]) & ((1U << remaining) - 1));
}
}
bool Journal::readHeader(size_t page, Header& header) {
  return flash_->read(page * kPageBytes, &header, sizeof(header));
}
bool Journal::clearBit(size_t page, size_t field, uint8_t slot) {
  const size_t offset = page * kPageBytes + field + (slot / 32) * 4;
  uint32_t word;
  if (!flash_->read(offset, &word, 4)) return false;
  word &= ~(1UL << (slot % 32));
  uint32_t check;
  return flash_->write(offset, &word, 4) && flash_->read(offset, &check, 4) && check == word;
}
bool Journal::begin(Flash& flash, uint64_t sessionFilter, bool freshSession) {
  flash_ = &flash; fault_ = false; pending_ = generation_ = lastSampleMs_ = 0;
  ackOffset_ = 0;
  peekValid_ = false;
  peekBatchCount_ = 0;
  appendPage_ = SIZE_MAX;
  const size_t count = flash.bytes() / kPageBytes;
  if (count == 0) {
    pages_.reset();
    pageCount_ = 0;
    return false;
  }
  if (pageCount_ != count || !pages_) {
    pages_.reset(new (std::nothrow) Page[count]());
    if (!pages_) {
      pageCount_ = 0;
      return false;
    }
    pageCount_ = count;
  } else {
    for (size_t i = 0; i < pageCount_; ++i) pages_[i] = Page{};
  }
  auto failBegin = [&]() {
    fault_ = true;
    pending_ = 0;
    pageCount_ = 0;
    pages_.reset();
    flash_ = nullptr;
    return false;
  };
  for (size_t page = 0; page < pageCount_; ++page) {
#if defined(ESP_PLATFORM)
    if ((page & 15U) == 15U) vTaskDelay(1);
#endif
    Header header;
    auto& state = pages_[page];
    if (!readHeader(page, header)) return failBegin();
    if (erased(&header, sizeof(header))) continue;
    if (header.magic != kMagic || header.version != kFormat ||
        (header.width != 32 && header.width != 64 && header.width != 128) ||
        header.crc != protocol::crc32(reinterpret_cast<const uint8_t*>(&header), 12)) {
      state.setUsable(false); fault_ = true; continue;
    }
    state.generation = header.generation; state.setWidth(header.width);
    if (state.generation > generation_) generation_ = state.generation;
    const uint8_t slots = slotsForWidth(kPageBytes - kHeaderBytes, state.width());
    // A brand-new user-started session replaces prior pages; headers alone
    // establish the highest generation without scanning all 1.375 MiB of data.
    if (freshSession) {
      state.setWidth(0);
      continue;
    }
    // A full page with every slot committed and acknowledged has no pending
    // data and can skip the 4 KiB payload scan on reboot.
    if (pageFullyAcknowledged(header.committed, header.acknowledged, slots)) {
      state.next = slots;
      continue;
    }
    bool belongs = false;
    // Read consecutive records together to avoid a flash transaction for
    // every slot during startup recovery. Each slot is still validated
    // separately before its commit/ACK state is considered.
    alignas(uint32_t) uint8_t batch[512];
    const size_t capacity = batchCapacityForWidth(sizeof(batch), state.width());
    for (size_t first = 0; first < slots; first += capacity) {
      const size_t batchSlots = slots - first < capacity ? slots - first : capacity;
      if (!flash.read(page * kPageBytes + kHeaderBytes + first * state.width(),
                      batch, batchSlots * state.width())) return failBegin();
      for (size_t index = 0; index < batchSlots; ++index) {
        const uint8_t slot = static_cast<uint8_t>(first + index);
        const auto* bytes = batch + index * state.width();
        if (erased(bytes, state.width())) {
          if (!bit(header.committed, slot)) { fault_ = true; state.setUsable(false); }
          continue;
        }
        state.next = slot + 1; // Torn writes burn a slot, never overwrite it.
        const bool committed = !bit(header.committed, slot);
        const bool unacknowledged = bit(header.acknowledged, slot);
        if (sessionFilter && memcmp(bytes + offsetof(Record, session),
                                    &sessionFilter, sizeof(sessionFilter)) != 0) {
          // A bit flip inside bytes 0..7 corrupts both session and CRC. Never
          // silently recycle a committed, unacknowledged corrupted slot.
          if (committed && unacknowledged && !validRecordBytes(bytes, state.width())) {
            fault_ = true;
            state.setUsable(false);
          }
          continue;
        }
        const bool recordValid = validRecordBytes(bytes, state.width());
        belongs = true;
        if (recordValid) {
          uint32_t sampleMs;
          memcpy(&sampleMs, bytes + offsetof(Record, sampleMs), sizeof(sampleMs));
          if (sampleMs > lastSampleMs_) lastSampleMs_ = sampleMs;
          if (!committed && !clearBit(page, offsetof(Header, committed), slot)) return failBegin();
        }
        // A valid torn commit has just been repaired and verified in flash.
        if ((committed || recordValid) && unacknowledged) {
          ++state.pending; ++pending_;
          if (!recordValid) fault_ = true;
        }
      }
    }
    // A new user-started session logically replaces the old one. Erase pages
    // lazily as needed, not all 1.375 MiB before the first measurement.
    if (sessionFilter && !belongs && state.usable()) {
      state.setWidth(0);
      state.next = 0;
      state.pending = 0;
    }
  }
  return true;
}
bool Journal::initialize(size_t page, size_t width) {
  if (pages_[page].pending || !pages_[page].usable() || generation_ >= UINT32_MAX - 1) return false;
  peekValid_ = false;
  peekBatchCount_ = 0;
  if (!flash_->erase(page * kPageBytes, kPageBytes)) { fault_ = true; return false; }
  // The erase already set the bitmap and reserved bytes. Only write the prefix.
  Header header;
  header.magic = kMagic; header.generation = ++generation_;
  header.width = width; header.version = kFormat;
  header.crc = protocol::crc32(reinterpret_cast<const uint8_t*>(&header), 12);
  uint8_t check[offsetof(Header, committed)];
  static_assert(sizeof(check) == 16);
  if (!flash_->write(page * kPageBytes, &header, sizeof(check)) ||
      !flash_->read(page * kPageBytes, check, sizeof(check)) ||
      memcmp(&header, check, sizeof(check)) != 0) {
    fault_ = true; pages_[page].setUsable(false); return false;
  }
  pages_[page] = {}; pages_[page].setWidth(width); pages_[page].generation = generation_;
  return true;
}
bool Journal::append(const Record& record) {
  if (!flash_ || !valid(record)) return false;
  if (!reconcileAcknowledgement()) return false;
  peekValid_ = false;
  peekBatchCount_ = 0;
  const size_t width = size(record.type);
  const size_t slots = slotsForWidth(kPageBytes - kHeaderBytes, width);
  const auto writable = [&](const Page& page) {
    return page.usable() && page.width() == width && page.next < slots;
  };
  // Only append creates pages. A successful write leaves the newest
  // writable page for this width known until full, failed or reopened.
  size_t chosen = appendPage_;
  if (chosen >= pageCount_ || !writable(pages_[chosen])) {
    chosen = pageCount_;
    uint32_t newest = 0;
    for (size_t i = 0; i < pageCount_; ++i) {
      if (writable(pages_[i]) && pages_[i].generation > newest) {
        chosen = i;
        newest = pages_[i].generation;
      }
    }
  }
  if (chosen == pageCount_) {
    uint32_t oldest = UINT32_MAX;
    for (size_t i = 0; i < pageCount_; ++i)
      if (pages_[i].usable() && !pages_[i].pending && pages_[i].generation < oldest) {
        chosen = i; oldest = pages_[i].generation;
      }
    if (chosen == pageCount_ || !initialize(chosen, width)) return false;
  }
  auto& page = pages_[chosen];
  const uint8_t slot = page.next++;
  const size_t offset = chosen * kPageBytes + kHeaderBytes + slot * width;
  uint8_t check[sizeof(Record)];
  if (!flash_->write(offset, &record, width) || !flash_->read(offset, check, width) ||
      memcmp(&record, check, width) || !clearBit(chosen, offsetof(Header, committed), slot)) {
    // Reopen before further writes: a failed commit may have reached flash.
    page.setUsable(false); fault_ = true; return false;
  }
  appendPage_ = chosen;
  ++page.pending; ++pending_; lastSampleMs_ = record.sampleMs; return true;
}
bool Journal::reconcileAcknowledgement() {
  if (!ackOffset_) return true;
  uint32_t word;
  if (!flash_->read(ackOffset_, &word, sizeof(word))) return false;
  if (word == ackAfter_) {
    --pages_[ackOffset_ / kPageBytes].pending;
    --pending_;
  } else if (word != ackBefore_) {
    fault_ = true;
    return false;
  }
  ackOffset_ = 0;
  return true;
}
bool Journal::locate(size_t& page, uint8_t& slot, Header& header) {
  if (!reconcileAcknowledgement()) return false;
  page = pageCount_; uint32_t oldest = UINT32_MAX;
  for (size_t i = 0; i < pageCount_; ++i)
    if (pages_[i].pending && pages_[i].generation < oldest) { page = i; oldest = pages_[i].generation; }
  if (page == pageCount_) return false;
  if (!readHeader(page, header)) { fault_ = true; return false; }
  const unsigned end = pages_[page].next;
  for (unsigned first = 0; first < end; first += 8) {
    // Committed is active low. An ACK clears the corresponding pending bit.
    const unsigned pending = header.acknowledged[first / 8] & ~header.committed[first / 8];
    if (!pending) continue;
    const unsigned candidate = first + static_cast<unsigned>(__builtin_ctz(pending));
    if (candidate >= end) break;
    slot = static_cast<uint8_t>(candidate);
    return true;
  }
  fault_ = true; return false;
}
bool Journal::readSlot(size_t page, uint8_t slot, Record& record) {
  const size_t width = pages_[page].width();
  if (width > sizeof(record) ||
      !flash_->read(page * kPageBytes + kHeaderBytes + slot * width, &record, width) ||
      size(record.type) != width || !valid(record)) {
    fault_ = true;
    return false;
  }
  return true;
}
bool Journal::peek(Record& record) {
  peekValid_ = false;
  peekBatchCount_ = 0;
  size_t page;
  uint8_t slot;
  Header header;
  if (!locate(page, slot, header) || !readSlot(page, slot, record)) return false;
  // The full fixed-size upload must not contain bytes from a previous row.
  const size_t width = pages_[page].width();
  memset(reinterpret_cast<uint8_t*>(&record) + width, 0, sizeof(record) - width);
  // Cache slot identity and ack word so immediate acknowledge() avoids
  // repeating the 352-page scan, header read, slot read and CRC32.
  const size_t wordOffset = (slot / 32) * sizeof(uint32_t);
  memcpy(&peekAckWord_, header.acknowledged + wordOffset, sizeof(peekAckWord_));
  peekPage_ = page;
  peekSlot_ = slot;
  memcpy(&peekRecord_, &record, width);
  peekValid_ = true;
  return true;
}
bool Journal::acknowledge(const Record& record) {
  peekBatchCount_ = 0;
  size_t page;
  uint8_t slot;
  uint32_t ackWord = 0;
  if (peekValid_ && !ackOffset_ && peekPage_ < pageCount_ &&
      pages_[peekPage_].pending &&
      size(record.type) == pages_[peekPage_].width() &&
      memcmp(&record, &peekRecord_, pages_[peekPage_].width()) == 0) {
    page = peekPage_;
    slot = peekSlot_;
    ackWord = peekAckWord_;
    peekValid_ = false;
  } else {
    peekValid_ = false;
    Header header;
    if (!locate(page, slot, header)) return false;
    Record oldest{};
    if (!readSlot(page, slot, oldest) || memcmp(&record, &oldest, pages_[page].width())) return false;
    const size_t wordOffset = (slot / 32) * sizeof(uint32_t);
    memcpy(&ackWord, header.acknowledged + wordOffset, sizeof(ackWord));
  }
  const size_t wordOffset = (slot / 32) * sizeof(uint32_t);
  ackBefore_ = ackWord;
  ackAfter_ = ackBefore_ & ~(uint32_t(1) << (slot % 32));
  ackOffset_ = page * kPageBytes + offsetof(Header, acknowledged) + wordOffset;
  const uint32_t before = pending_;
  // The bit can reach flash even if the write or its readback reports an
  // error. Resolve that word before advancing to another record.
  flash_->write(ackOffset_, &ackAfter_, sizeof(ackAfter_));
  return reconcileAcknowledgement() && pending_ < before;
}
bool Journal::peekBatch(uint8_t* packedOut, size_t maxBytes,
                        protocol::EnvironmentalSensorType& outType,
                        uint8_t& outCount, uint16_t& outWidth,
                        uint64_t& outSession, uint32_t& outLastSampleMs,
                        uint32_t& outLastCrc) {
  outCount = 0;
  peekValid_ = false;
  peekBatchCount_ = 0;
  if (!packedOut || !flash_) return false;
  size_t page;
  uint8_t firstSlot;
  Header header;
  if (!locate(page, firstSlot, header)) return false;
  const uint16_t width = pages_[page].width();
  if (!width || maxBytes < width) return false;
  const size_t maxByBytes = batchCapacityForWidth(maxBytes, width);
  const uint8_t maxSlots = static_cast<uint8_t>(
      maxByBytes < kMaxBatchRecords ? maxByBytes : kMaxBatchRecords);
  const unsigned end = pages_[page].next;
  uint8_t count = 0;
  while (count < maxSlots && firstSlot + count < end) {
    const uint8_t slot = static_cast<uint8_t>(firstSlot + count);
    // Stop at any non-pending or uncommitted slot so the batch stays contiguous.
    if (bit(header.committed, slot) || !bit(header.acknowledged, slot)) break;
    ++count;
  }
  if (!count) return false;
  if (!flash_->read(page * kPageBytes + kHeaderBytes + size_t(firstSlot) * width,
                    packedOut, size_t(count) * width)) {
    fault_ = true;
    return false;
  }
  uint64_t session = 0;
  uint32_t lastSampleMs = 0;
  uint32_t lastCrc = 0;
  protocol::EnvironmentalSensorType type{};
  for (uint8_t i = 0; i < count; ++i) {
    const uint8_t* row = packedOut + size_t(i) * width;
    if (!validRecordBytes(row, width)) {
      if (i == 0) {
        fault_ = true;
        return false;
      }
      count = i;
      break;
    }
    uint64_t rowSession = 0;
    uint32_t rowSampleMs = 0;
    memcpy(&rowSession, row + offsetof(Record, session), sizeof(rowSession));
    memcpy(&rowSampleMs, row + offsetof(Record, sampleMs), sizeof(rowSampleMs));
    const auto rowType = static_cast<protocol::EnvironmentalSensorType>(row[offsetof(Record, type)]);
    if (i == 0) {
      session = rowSession;
      type = rowType;
    } else if (rowSession != session || rowType != type || rowSampleMs <= lastSampleMs) {
      count = i;
      break;
    }
    lastSampleMs = rowSampleMs;
    memcpy(&lastCrc, row + width - sizeof(lastCrc), sizeof(lastCrc));
  }
  peekPage_ = page;
  peekSlot_ = firstSlot;
  peekBatchCount_ = count;
  outType = type;
  outCount = count;
  outWidth = width;
  outSession = session;
  outLastSampleMs = lastSampleMs;
  outLastCrc = lastCrc;
  return count > 0;
}
bool Journal::acknowledgeBatch(uint8_t count) {
  if (!flash_ || !count || count > peekBatchCount_ || peekPage_ >= pageCount_) {
    return false;
  }
  peekBatchCount_ = 0;
  peekValid_ = false;
  if (!reconcileAcknowledgement()) {
    return false;
  }
  const size_t page = peekPage_;
  const uint8_t firstSlot = peekSlot_;
  const uint16_t width = pages_[page].width();
  const uint8_t slots = width ? slotsForWidth(kPageBytes - kHeaderBytes, width) : 0;
  if (!slots || size_t(firstSlot) + count > slots || pages_[page].pending < count ||
      pending_ < count) {
    return false;
  }
  Header header;
  if (!readHeader(page, header)) { fault_ = true; return false; }
  // Verify every targeted slot is committed and unacknowledged before mutating flash.
  for (uint8_t i = 0; i < count; ++i) {
    const uint8_t s = static_cast<uint8_t>(firstSlot + i);
    if (bit(header.committed, s) || !bit(header.acknowledged, s)) {
      fault_ = true;
      return false;
    }
  }
  // Clear all count acknowledged bits in 1 or 2 32-bit word writes.
  uint8_t cleared = 0;
  while (cleared < count) {
    const uint8_t slot = static_cast<uint8_t>(firstSlot + cleared);
    const size_t wordIdx = slot / 32;
    const size_t wordOffset = wordIdx * sizeof(uint32_t);
    uint32_t word = 0;
    memcpy(&word, header.acknowledged + wordOffset, sizeof(word));
    uint32_t updated = word;
    uint8_t inWord = 0;
    while (cleared + inWord < count && ((firstSlot + cleared + inWord) / 32) == wordIdx) {
      const uint8_t s = static_cast<uint8_t>(firstSlot + cleared + inWord);
      updated &= ~(uint32_t(1) << (s % 32));
      ++inWord;
    }
    const size_t flashOff = page * kPageBytes + offsetof(Header, acknowledged) + wordOffset;
    uint32_t check = 0;
    if (!flash_->write(flashOff, &updated, sizeof(updated)) ||
        !flash_->read(flashOff, &check, sizeof(check)) || check != updated) {
      fault_ = true;
      return false;
    }
    pages_[page].pending -= inWord;
    pending_ -= inWord;
    cleared += inWord;
  }
  return true;
}
}  // namespace lil::recording
