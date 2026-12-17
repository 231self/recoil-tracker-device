// Host unit tests for the bounded serialized-chunk queue
// (firmware/recoil-tracker/chunk_queue.*): FIFO order, wrap-around after
// acks/pops, and the no-spill contract when every slot is occupied.
//
// Build (from the repo root):
//   g++ -std=c++11 -Wall -Wextra -Werror -Ifirmware/recoil-tracker \
//     firmware/host-tests/chunk_queue_test.cpp \
//     firmware/recoil-tracker/chunk_queue.cpp -o build/chunk_queue_test
//   ./build/chunk_queue_test
// Exit 0 = all checks pass.

#include <cstdio>
#include <cstring>
#include <string>

#include "chunk_queue.h"

namespace {

int failures = 0;

void check(bool ok, const std::string& what, const std::string& detail = "") {
  if (ok) {
    std::printf("PASS %s\n", what.c_str());
  } else {
    failures++;
    std::printf("FAIL %s%s%s\n", what.c_str(), detail.empty() ? "" : ": ",
                detail.c_str());
  }
}

void fillSlot(ble::SerializedChunkQueue& q, const char* data) {
  char* tail = q.writeTail();
  check(tail != nullptr, "writeTail available before commit");
  if (tail) {
    std::strncpy(tail, data, ble::SerializedChunkQueue::kSlotBytes - 1);
  }
}

void testFifoAndPopWrap() {
  ble::SerializedChunkQueue q;
  check(q.empty() && q.size() == 0 && !q.full(), "empty queue initial state");

  // Fill all slots with distinct payloads.
  for (size_t i = 0; i < ble::SerializedChunkQueue::kSlots; ++i) {
    char payload[16];
    std::snprintf(payload, sizeof payload, "chunk-%u", unsigned(i));
    fillSlot(q, payload);
    check(q.commitTail(uint32_t(100 + i), std::strlen(payload)),
          "commit slot " + std::to_string(i));
  }
  check(q.full() && q.size() == ble::SerializedChunkQueue::kSlots,
        "queue full after all slots committed");

  // No spill: a full queue exposes no writable tail and refuses commit.
  check(q.writeTail() == nullptr, "full queue writeTail == nullptr");
  check(!q.commitTail(999, 1), "full queue refuses commitTail");

  // Front is oldest; popping advances in insertion order.
  for (size_t i = 0; i < ble::SerializedChunkQueue::kSlots; ++i) {
    const ble::SerializedChunkQueue::Chunk& c = q.front();
    char expected[16];
    std::snprintf(expected, sizeof expected, "chunk-%u", unsigned(i));
    check(c.index == uint32_t(100 + i), "fifo index " + std::to_string(i));
    check(std::strcmp(c.data, expected) == 0, "fifo payload " + std::to_string(i));
    q.popFront();
  }
  check(q.empty() && q.size() == 0, "empty after popping every chunk");

  // Wrap-around: pop one then enqueue again without disturbing later slots.
  fillSlot(q, "one");
  q.commitTail(1, 3);
  fillSlot(q, "two");
  q.commitTail(2, 3);
  q.popFront();
  fillSlot(q, "three");
  q.commitTail(3, 5);
  check(q.front().index == 2 && std::strcmp(q.front().data, "two") == 0,
        "front after wrap is chunk 2");
  q.popFront();
  check(q.front().index == 3 && std::strcmp(q.front().data, "three") == 0,
        "wrapped tail appended behind chunk 2");
  q.popFront();
  check(q.empty(), "queue empty after wrapped chunks popped");
}

void testClearAndBounds() {
  ble::SerializedChunkQueue q;
  fillSlot(q, "abc");
  check(!q.commitTail(0, ble::SerializedChunkQueue::kSlotBytes + 1),
        "over-capacity length refused");
  check(q.commitTail(7, 3), "valid commit after rejected oversized one");
  q.clear();
  check(q.empty() && q.size() == 0 && !q.full(), "clear resets queue");
  check(q.writeTail() != nullptr, "writable after clear");

  // Repeated full cycles cannot leak a slot.
  for (int cycle = 0; cycle < 20; ++cycle) {
    while (!q.full()) {
      fillSlot(q, "x");
      if (!q.commitTail(uint32_t(cycle), 1)) {
        check(false, "commit during cycle " + std::to_string(cycle));
        break;
      }
    }
    if (!q.full() || q.writeTail() != nullptr) {
      check(false, "queue must stay bounded at full on cycle " +
                       std::to_string(cycle));
    }
    while (!q.empty()) q.popFront();
  }
  check(q.empty(), "queue empty after 20 full cycles");
}

}  // namespace

int main() {
  testFifoAndPopWrap();
  testClearAndBounds();
  if (failures == 0) {
    std::printf("CHUNK_QUEUE_TESTS_OK\n");
    return 0;
  }
  std::printf("CHUNK_QUEUE_TESTS_FAIL %d failure(s)\n", failures);
  return 1;
}
