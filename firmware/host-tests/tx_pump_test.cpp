// Host unit tests for the record-data fragment pump state machine
// (firmware/recoil-tracker/tx_pump.*). Covers the hardware-reported
// dead-sender regression: a chunk queued while no central was present
// must transition blocked -> queued -> sending -> sent by itself once a
// central connects and subscribes, with the offset persisting across a
// disconnect, and the readiness state visible at every step.
//
// Build (from the repo root):
//   g++ -std=c++11 -Wall -Wextra -Werror -Ifirmware/recoil-tracker
//     firmware/host-tests/tx_pump_test.cpp
//     firmware/recoil-tracker/tx_pump.cpp -o build/tx_pump_test
//   ./build/tx_pump_test
// Exit 0 = all checks pass.

#include <cstdio>
#include <string>

#include "tx_pump.h"

namespace {

int failures = 0;

void check(bool ok, const char* what, const std::string& detail = "") {
  if (ok) {
    std::printf("PASS %s\n", what);
  } else {
    failures++;
    std::printf("FAIL %s%s%s\n", what, detail.empty() ? "" : ": ",
                detail.c_str());
  }
}

std::string state(ble::TxPump& pump, bool connected, bool subscribed) {
  ble::TxPumpInputs in{connected, subscribed, 0};
  return pump.stateName(in);
}

// 60-byte payload, chunkIndex 0: header "#0|60|" is 6 bytes, so the first
// fragment carries 14 payload bytes and three more fragments (20/20/6)
// finish the chunk -> 4 fragments, 60 bytes total.
void testFullSendLifecycle() {
  ble::TxPump pump;
  static const char kJson[] =
      "012345678901234567890123456789012345678901234567890123456789";  // 60
  const size_t kLen = 60;
  const uint32_t kInterval = ble::TxPump::kInitialIntervalUs;

  pump.queue(kJson, kLen, 0, /*nowUs=*/1000);
  check(state(pump, false, false) == "blocked",
        "queued with no central -> blocked");
  check(!pump.shouldAttempt({false, false, 2000}),
        "blocked pump does not attempt");
  check(pump.attempts() == 0 && pump.progress() == 0,
        "no attempts while blocked");

  check(state(pump, true, false) == "waiting-cccd",
        "connected but unsubscribed -> waiting-cccd");
  check(!pump.shouldAttempt({true, false, 3000}),
        "unsubscribed pump does not attempt");

  check(state(pump, true, true) == "queued",
        "ready with nothing sent -> queued");
  check(pump.shouldAttempt({true, true, 100000}),
        "ready pump attempts immediately after queue");
  ble::TxPump::Plan plan = pump.plan();
  check(plan.header && plan.headerBytes == 6 && plan.payloadBytes == 14 &&
            plan.totalBytes == 20,
        "first fragment = header + 14 payload bytes",
        std::to_string(plan.totalBytes));
  pump.commit(/*sent=*/true, /*durationUs=*/100);
  check(pump.fragmentsSent() == 1 && pump.bytesSent() == 14 &&
            pump.progress() == 14,
        "first fragment committed");
  check(state(pump, true, true) == "sending",
        "after first fragment -> sending");

  // Pacing: same instant -> no attempt; interval elapsed -> attempt.
  check(!pump.shouldAttempt({true, true, 100000}),
        "pacing blocks immediate re-attempt");
  check(pump.shouldAttempt({true, true, 100000 + kInterval}),
        "attempt allowed once interval elapsed");
  plan = pump.plan();
  check(!plan.header && plan.payloadBytes == 20 && plan.totalBytes == 20,
        "second fragment = raw continuation",
        std::to_string(plan.totalBytes));
  pump.commit(true, 100);
  check(pump.progress() == 34, "two fragments -> offset 34",
        std::to_string(pump.progress()));

  // Disconnect mid-send: state reports blocked, offset preserved.
  check(state(pump, false, true) == "blocked",
        "mid-send disconnect -> blocked");
  check(!pump.shouldAttempt({false, true, 500000}),
        "no attempt while disconnected");
  check(pump.progress() == 34, "offset preserved across disconnect",
        std::to_string(pump.progress()));

  // Reconnect: self-starts at the SAME offset (no resume command).
  uint32_t reconnectUs = 500000 + kInterval;
  check(pump.shouldAttempt({true, true, reconnectUs}),
        "reconnect re-enables attempts without resume");
  plan = pump.plan();
  check(!plan.header && plan.payloadBytes == 20 && plan.payload[0] == kJson[34],
        "continues from the preserved offset",
        std::to_string(plan.payload - kJson));
  pump.commit(true, 100);
  check(pump.progress() == 54, "three fragments -> offset 54",
        std::to_string(pump.progress()));

  // Final fragment carries the remaining 6 bytes.
  check(pump.shouldAttempt({true, true, reconnectUs + kInterval}),
        "final attempt eligible");
  plan = pump.plan();
  check(plan.payloadBytes == 6, "last fragment carries the remainder",
        std::to_string(plan.payloadBytes));
  pump.commit(true, 100);

  check(!pump.active() && state(pump, true, true) == "sent",
        "fully transmitted -> sent");
  check(pump.progress() == 60 && pump.fragmentsSent() == 4 &&
            pump.bytesSent() == 60,
        "4 fragments, 60 payload bytes",
        std::to_string(pump.fragmentsSent()) + "/" +
            std::to_string(pump.bytesSent()));
  check(!pump.shouldAttempt({true, true, reconnectUs + 10 * kInterval}),
        "no attempts after completion");
}

void testTerminalMarker() {
  ble::TxPump pump;
  pump.queue("", 0, 7, 0);
  check(state(pump, true, true) == "queued", "marker queued");
  check(pump.shouldAttempt({true, true, 0}), "marker attempt eligible");
  ble::TxPump::Plan plan = pump.plan();
  check(plan.header && plan.payloadBytes == 0 && plan.totalBytes == 5,
        "terminal marker = header only (#7|0| = 5 bytes)",
        std::to_string(plan.totalBytes));
  pump.commit(true, 100);
  check(!pump.active() && state(pump, true, true) == "sent",
        "marker completes immediately");
  check(pump.bytesSent() == 0, "marker carries no payload bytes");
}

void testFailureAndBackoff() {
  ble::TxPump pump;
  // 60-byte payload so the chunk stays active across these attempts.
  static const char kJson[] =
      "012345678901234567890123456789012345678901234567890123456789";  // 60
  pump.queue(kJson, 60, 0, 0);
  check(pump.shouldAttempt({true, true, 0}), "attempt 1 eligible");
  pump.plan();
  pump.commit(/*sent=*/false, 100);  // transport reported failure
  check(pump.progress() == 0 && pump.stalls() == 1 && pump.attempts() == 1,
        "failed send: no advance, stall+attempt counted");
  // A failed attempt consumed the pacing slot: retry waits one interval.
  check(!pump.shouldAttempt({true, true, 1000}),
        "failed attempt is paced, not spun");
  check(pump.shouldAttempt({true, true, ble::TxPump::kInitialIntervalUs}),
        "failed attempt retried after interval");

  // A send that blocks >= kStallThresholdUs inside the stack backs off
  // (interval doubles: the next attempt needs kInitialIntervalUs more).
  pump.plan();
  pump.commit(true, ble::TxPump::kStallThresholdUs + 1);
  check(pump.active() && pump.progress() == 14,
        "chunk still active after first successful fragment",
        std::to_string(pump.progress()));
  check(pump.stalls() == 2, "credit-wait stall counted");
  // lastAttempt was kInitialIntervalUs and the interval doubled to
  // 2*kInitialIntervalUs -> next eligibility at 3*kInitialIntervalUs.
  check(!pump.shouldAttempt({true, true, 3 * ble::TxPump::kInitialIntervalUs - 1}),
        "backoff: interval doubled after stall");
  check(pump.shouldAttempt({true, true, 3 * ble::TxPump::kInitialIntervalUs}),
        "attempt allowed after doubled interval");

  // Header cannot fit -> Err state.
  ble::TxPump err;
  // "#4294967295|4294967295|" is 23 bytes -> cannot fit a 20-byte fragment.
  err.queue("x", 0xFFFFFFFFu, 0xFFFFFFFFu, 0);
  char hdr[24];
  check(err.buildHeader(hdr, sizeof hdr) == -1 &&
            state(err, true, true) == "err",
        "oversized header -> err state");
}

void testCancelAndSessionRestart() {
  ble::TxPump pump;
  static const char kJson[] = "payload";
  pump.queue(kJson, 7, 0, 0);
  check(state(pump, true, true) == "queued", "queued before cancel");
  pump.cancel();
  check(state(pump, true, true) == "idle" && !pump.active(),
        "cancel -> idle (session restart drops stale sends)");
}


void testLargeFragmentBudgetAndMtuTruncationCommit() {
  ble::TxPump pump;
  pump.setFragmentBytes(ble::TxPump::kMaxFragmentBytes);
  check(pump.fragmentBytes() == 244, "fragment budget clamped to 244 max");
  pump.setFragmentBytes(1);
  check(pump.fragmentBytes() == 20, "fragment budget clamped to 20 min");
  pump.setFragmentBytes(ble::TxPump::kMaxFragmentBytes);

  static char kJson[301];
  for (size_t i = 0; i < 300; ++i) kJson[i] = char('a' + (i % 26));
  kJson[300] = '\0';
  pump.queue(kJson, 300, 0, 0);
  check(pump.shouldAttempt({true, true, 0}), "large-budget attempt 1");
  ble::TxPump::Plan plan = pump.plan();
  // Header "#0|300|" is 7 bytes; budget 244 -> 237 payload bytes planned.
  check(plan.header && plan.headerBytes == 7 && plan.payloadBytes == 237 &&
            plan.totalBytes == 244,
        "planned first fragment fills the 244-byte budget",
        std::to_string(plan.payloadBytes));
  // A default-MTU central truncates the notification to 20 bytes:
  // 7 header bytes + 13 payload bytes actually sent.
  pump.commit(true, 100, 13);
  check(pump.progress() == 13 && pump.bytesSent() == 13,
        "partial commit advances only by the MTU-truncated payload",
        std::to_string(pump.progress()));

  check(pump.shouldAttempt({true, true, ble::TxPump::kInitialIntervalUs}),
        "large-budget attempt 2");
  plan = pump.plan();
  check(!plan.header && plan.payloadBytes == 244,
        "continuation plans the full 244-byte budget",
        std::to_string(plan.payloadBytes));
  pump.commit(true, 100, 244);  // peer MTU 247 carried the whole fragment
  check(pump.progress() == 257, "second fragment advances by 244",
        std::to_string(pump.progress()));

  check(pump.shouldAttempt({true, true, 2 * ble::TxPump::kInitialIntervalUs}),
        "large-budget final attempt");
  plan = pump.plan();
  check(!plan.header && plan.payloadBytes == 43 && plan.payload[0] == kJson[257],
        "final fragment starts at the truncated offset",
        std::to_string(plan.payloadBytes));
  pump.commit(true, 100, 43);
  check(!pump.active() && pump.progress() == 300 && pump.bytesSent() == 300,
        "truncated + full fragments together complete the chunk",
        std::to_string(pump.bytesSent()));
}

}  // namespace

int main() {
  testFullSendLifecycle();
  testTerminalMarker();
  testFailureAndBackoff();
  testCancelAndSessionRestart();
  testLargeFragmentBudgetAndMtuTruncationCommit();

  if (failures == 0) {
    std::printf("TX_PUMP_TESTS_OK\n");
    return 0;
  }
  std::printf("TX_PUMP_TESTS_FAIL %d failure(s)\n", failures);
  return 1;
}
