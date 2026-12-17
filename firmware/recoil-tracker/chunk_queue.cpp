#include "chunk_queue.h"

namespace ble {

constexpr size_t SerializedChunkQueue::kSlots;
constexpr size_t SerializedChunkQueue::kSlotBytes;

char* SerializedChunkQueue::writeTail() {
  if (count_ >= kSlots) return nullptr;
  size_t tail = (size_t(head_) + size_t(count_)) % kSlots;
  return slots_[tail].data;
}

bool SerializedChunkQueue::commitTail(uint32_t index, size_t length) {
  if (count_ >= kSlots || length > kSlotBytes) return false;
  size_t tail = (size_t(head_) + size_t(count_)) % kSlots;
  slots_[tail].index = index;
  slots_[tail].length = uint16_t(length);
  count_++;
  return true;
}

const SerializedChunkQueue::Chunk& SerializedChunkQueue::front() const {
  return slots_[head_];
}

void SerializedChunkQueue::popFront() {
  if (count_ == 0) return;
  head_ = uint8_t((head_ + 1) % kSlots);
  count_--;
}

void SerializedChunkQueue::clear() {
  head_ = 0;
  count_ = 0;
}

}  // namespace ble
