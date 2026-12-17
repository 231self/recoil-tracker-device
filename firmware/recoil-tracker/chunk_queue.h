// Bounded in-memory queue of serialized SyncChunk payloads awaiting ack.
//
// The tracker can complete several motion segments while an earlier chunk
// is still being transferred. Each successfully serialized segment owns
// one fixed slot until the app's SyncAck pops it from the front. The queue
// never wraps over an unacked slot: when all slots are occupied, writeTail
// returns nullptr and the caller drops the new segment honestly (counted in
// the heartbeat, never overwritten, never added to the record-summary
// claim). Session stop drains every queued chunk before the terminal
// marker is emitted.
//
// Pure C++ (no Arduino dependencies) so the host tests exercise the ring
// directly; the sketch owns one static instance.
#ifndef RECOIL_TRACKER_CHUNK_QUEUE_H
#define RECOIL_TRACKER_CHUNK_QUEUE_H

#include <stddef.h>
#include <stdint.h>

namespace ble {

class SerializedChunkQueue {
 public:
  // Five slots cover the burst while the negotiated-MTU fragment pump
  // drains a chunk; one slot is 16 KiB (a 256-sample segment's canonical
  // JSON is ~7-12 KiB; an over-capacity serialization fails closed).
  static constexpr size_t kSlots = 5;
  static constexpr size_t kSlotBytes = 16384;

  struct Chunk {
    uint32_t index = 0;
    uint16_t length = 0;
    char data[kSlotBytes];
  };

  SerializedChunkQueue() = default;

  /** True when every slot holds an unacked chunk (writeTail returns null). */
  bool full() const { return count_ == kSlots; }
  bool empty() const { return count_ == 0; }
  size_t size() const { return count_; }

  /**
   * Writable data area of the next free slot, or nullptr when full. The
   * caller serializes into it, then calls commitTail with the exact byte
   * length; nothing is visible to the transmitter until commitTail.
   */
  char* writeTail();

  /** Publishes the tail slot with [index] and [length]; false if full/bad. */
  bool commitTail(uint32_t index, size_t length);

  /** Oldest unacked chunk (valid only when !empty()). */
  const Chunk& front() const;

  /** Removes the oldest chunk (the app acked it). */
  void popFront();

  /** Drops every queued chunk (session restart). */
  void clear();

 private:
  Chunk slots_[kSlots];
  uint8_t head_ = 0;
  uint8_t count_ = 0;
};

}  // namespace ble

#endif  // RECOIL_TRACKER_CHUNK_QUEUE_H
