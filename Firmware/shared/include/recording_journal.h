#pragma once

#include <memory>
#include <new>
#include "recording_protocol.h"

namespace lil::recording {
class Flash {
 public:
  virtual ~Flash() = default;
  virtual size_t bytes() const = 0;
  virtual bool read(size_t offset, void* data, size_t length) = 0;
  virtual bool write(size_t offset, const void* data, size_t length) = 0;
  virtual bool erase(size_t offset, size_t length) = 0;
};

// Append-only pages. A slot is committed only after its CRC passes readback.
// Acknowledgements clear a separate bit; only pages without pending data recycle.
class Journal {
 public:
  static constexpr size_t kPageBytes = 4096, kHeaderBytes = 64;
  bool begin(Flash& flash, uint64_t sessionFilter = 0, bool freshSession = false);
  bool replaceSession(uint64_t session) { return flash_ && begin(*flash_, session, session != 0); }
  bool append(const Record& record);
  bool peek(Record& record);
  bool acknowledge(const Record& record);
  // Read up to kMaxBatchRecords contiguous pending records from the oldest page
  // into packedOut in a single flash read for ESP-NOW v2.0 batch sync.
  bool peekBatch(uint8_t* packedOut, size_t maxBytes,
                 protocol::EnvironmentalSensorType& outType, uint8_t& outCount,
                 uint16_t& outWidth, uint64_t& outSession,
                 uint32_t& outLastSampleMs, uint32_t& outLastCrc);
  bool acknowledgeBatch(uint8_t count);
  uint32_t pending() const { return pending_; }
  bool fault() const { return fault_; }
  uint32_t lastSampleMs() const { return lastSampleMs_; }
  size_t capacity(protocol::EnvironmentalSensorType type) const {
    const size_t width = size(type);
    constexpr size_t payload = kPageBytes - kHeaderBytes;
    const size_t slots = width == 32 ? payload / 32 :
                         width == 64 ? payload / 64 :
                         width == 128 ? payload / 128 : 0;
    return pageCount_ * slots;
  }
 private:
  struct Page {
    uint32_t generation = 0;
    uint8_t next = 0, pending = 0;
    // widthCode: 0=none, 1=32, 2=64, 3=128; bit 7 = usable.
    uint8_t flags = 0x80;
    uint8_t reserved = 0;
#if defined(__GNUC__) || defined(__clang__)
    [[gnu::always_inline]]
#endif
    uint16_t width() const {
      const uint8_t c = flags & 3U;
      return c ? static_cast<uint16_t>(16U << c) : uint16_t(0);
    }
    void setWidth(size_t w) {
      const uint8_t c = w == 32 ? 1 : w == 64 ? 2 : w == 128 ? 3 : 0;
      flags = static_cast<uint8_t>((flags & 0x80U) | c);
    }
    bool usable() const { return (flags & 0x80U) != 0; }
    void setUsable(bool u) { flags = u ? static_cast<uint8_t>(flags | 0x80U) : static_cast<uint8_t>(flags & 0x7FU); }
  };
  static_assert(sizeof(Page) == 8);
  struct Header {
    uint32_t magic, generation;
    uint16_t width, version;
    uint32_t crc;
    uint8_t committed[16], acknowledged[16], reserved[16];
  };
  static_assert(sizeof(Header) == kHeaderBytes);
  bool clearBit(size_t page, size_t field, uint8_t slot);
  bool readHeader(size_t page, Header& header);
  bool initialize(size_t page, size_t width);
  bool readSlot(size_t page, uint8_t slot, Record& record);
  bool locate(size_t& page, uint8_t& slot, Header& header);
  bool reconcileAcknowledgement();
  Flash* flash_ = nullptr;
  std::unique_ptr<Page[]> pages_;
  size_t pageCount_ = 0, appendPage_ = SIZE_MAX;
  uint32_t generation_ = 0, pending_ = 0;
  uint32_t lastSampleMs_ = 0;
  size_t ackOffset_ = 0;
  uint32_t ackBefore_ = 0, ackAfter_ = 0;
  // Cache the last peek() slot so acknowledge() skips a duplicate 352-page
  // scan, header read, record read and CRC32 check while preserving exact match.
  size_t peekPage_ = SIZE_MAX;
  uint8_t peekSlot_ = 0;
  uint8_t peekBatchCount_ = 0;
  uint32_t peekAckWord_ = 0;
  Record peekRecord_{};
  bool peekValid_ = false;
  bool fault_ = false;
};
}  // namespace lil::recording
