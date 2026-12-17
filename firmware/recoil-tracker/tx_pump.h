// Pure record-data fragment-send state machine for the tracker BLE
// service (host-testable; ble_service supplies only the transport and the
// BLE readiness inputs).
//
// Design invariants (see protocol/gatt-binding.md record-data):
// - queue() works regardless of connection state: a chunk queued while no
//   central is present starts transmitting BY ITSELF once a central is
//   connected and record-data is subscribed — no resume command needed to
//   start a queued transfer (resume stays for re-sending from an index).
// - the send offset persists across disconnects (an in-flight chunk
//   survives a link drop and continues on reconnect).
// - at most one fragment per shouldAttempt() == true, paced by an adaptive
//   interval so the BLE stack's TX credit pool never empties.
// - every readiness decision is observable via state()/stateName().
#ifndef RECOIL_TRACKER_TX_PUMP_H
#define RECOIL_TRACKER_TX_PUMP_H

#include <stddef.h>
#include <stdint.h>

namespace ble {

// Readiness inputs observed from the BLE stack each loop pass.
struct TxPumpInputs {
  bool connected;
  bool subscribed;  // record-data CCCD notify-enabled
  uint32_t nowUs;
};

class TxPump {
 public:
  enum class State : uint8_t {
    Idle,          // nothing queued
    Queued,        // active, ready, no fragment sent yet
    Blocked,       // active but no central connected
    WaitingCccd,   // connected but record-data not subscribed
    Sending,       // active, ready, >=1 fragment sent
    Sent,          // last queued chunk fully transmitted
    Err,           // header could not be built (defensive)
  };

  static constexpr uint32_t kInitialIntervalUs = 10000;  // conservative start
  static constexpr uint32_t kMinIntervalUs = 5000;       // never faster
  static constexpr uint32_t kMaxIntervalUs = 100000;     // backoff cap
  static constexpr uint32_t kStallThresholdUs = 5000;    // send blocked >= 5 ms
  static constexpr uint32_t kFastShrinkStreak = 8;       // fast sends before speed-up
  static constexpr size_t kFragmentBytes = 20;  // default / minimum ATT payload (MTU 23 - 3)
  static constexpr size_t kMaxFragmentBytes = 244;  // max ATT notify payload (MTU 247 - 3)

  // What the transport must transmit on the current attempt.
  struct Plan {
    bool header;              // first fragment carries "#<idx>|<len>|"
    size_t headerBytes;       // length of that header
    const char* payload;      // json + offset (nullptr when payloadBytes 0)
    size_t payloadBytes;      // payload bytes to append
    size_t totalBytes;        // full notification length
  };

  // (Re)start a send. nowUs seeds the pacing timer so the first fragment
  // is eligible immediately. The payload pointer must stay valid until
  // active() goes false.
  void queue(const char* json, size_t len, uint32_t chunkIndex,
             uint32_t nowUs);
  void cancel();

  // Maximum fragment budget planned per attempt. The firmware sets this
  // to kMaxFragmentBytes and lets ArduinoBLE truncate to the negotiated
  // peer MTU; commit() receives the actual payload bytes the stack wrote
  // so the offset advances by the truncated amount too (a default-MTU
  // peer works unchanged). Clamped to [kFragmentBytes, kMaxFragmentBytes].
  void setFragmentBytes(size_t bytes);
  size_t fragmentBytes() const { return fragmentBytes_; }

  // True when readiness + pacing allow ONE fragment attempt this pass.
  // When true, the caller must call plan(), transmit, then commit().
  bool shouldAttempt(const TxPumpInputs& in);
  Plan plan();  // valid after shouldAttempt() returned true
  void commit(bool sent, uint32_t durationUs);
  /**
   * Commit an attempt whose transport wrote only [actualPayloadBytes] of
   * the planned payload (ATT MTU truncation).
   */
  void commit(bool sent, uint32_t durationUs, size_t actualPayloadBytes);

  State state(const TxPumpInputs& in) const;
  const char* stateName(const TxPumpInputs& in) const;  // heartbeat spelling

  // "#<chunkIndex>|<totalLen>|" — writes the header and returns its
  // length, or -1 when it cannot fit fragmentBytes_ (marks Err).
  int buildHeader(char* out, size_t cap);

  bool active() const { return active_; }
  size_t progress() const { return offset_; }  // payload bytes handed over
  uint32_t chunkIndex() const { return chunkIndex_; }
  uint32_t attempts() const { return attempts_; }
  uint32_t fragmentsSent() const { return fragments_; }
  uint32_t bytesSent() const { return bytes_; }
  uint32_t stalls() const { return stalls_; }

 private:
  const char* json_ = nullptr;
  size_t total_ = 0;
  size_t offset_ = 0;
  size_t fragmentBytes_ = kFragmentBytes;
  uint32_t chunkIndex_ = 0;
  bool active_ = false;
  bool headerPending_ = true;
  bool done_ = false;      // a full chunk was transmitted (state Sent)
  bool error_ = false;
  bool attempted_ = false; // pacing seed consumed
  uint32_t intervalUs_ = kInitialIntervalUs;
  uint32_t lastAttemptUs_ = 0;
  uint32_t fastStreak_ = 0;
  uint32_t attempts_ = 0;
  uint32_t fragments_ = 0;
  uint32_t bytes_ = 0;
  uint32_t stalls_ = 0;
  Plan pending_{};
};

}  // namespace ble

#endif  // RECOIL_TRACKER_TX_PUMP_H
