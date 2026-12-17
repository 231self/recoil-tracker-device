#include "tx_pump.h"

#include <stdio.h>
#include <string.h>

namespace ble {

void TxPump::queue(const char* json, size_t len, uint32_t chunkIndex,
                   uint32_t nowUs) {
  json_ = json;
  total_ = len;
  chunkIndex_ = chunkIndex;
  offset_ = 0;
  headerPending_ = true;
  active_ = true;
  done_ = false;
  error_ = false;
  attempted_ = false;
  fastStreak_ = 0;
  intervalUs_ = kInitialIntervalUs;
  // Seed the pacing timer so the first fragment is eligible immediately.
  lastAttemptUs_ = nowUs - intervalUs_;
}

void TxPump::cancel() {
  active_ = false;
  done_ = false;
  error_ = false;
  json_ = nullptr;
}

void TxPump::setFragmentBytes(size_t bytes) {
  if (bytes < kFragmentBytes) bytes = kFragmentBytes;
  if (bytes > kMaxFragmentBytes) bytes = kMaxFragmentBytes;
  fragmentBytes_ = bytes;
}

bool TxPump::shouldAttempt(const TxPumpInputs& in) {
  if (!active_ || error_) return false;
  if (!in.connected) return false;    // blocked: no central
  if (!in.subscribed) return false;   // waiting-cccd: no notify enabled
  if (attempted_ && uint32_t(in.nowUs - lastAttemptUs_) < intervalUs_) {
    return false;  // pacing interval not elapsed
  }
  lastAttemptUs_ = in.nowUs;
  attempted_ = true;
  return true;
}

TxPump::Plan TxPump::plan() {
  Plan p{};
  if (!active_) return p;
  if (headerPending_) {
    char tmp[24];
    int hlen = snprintf(tmp, sizeof tmp, "#%lu|%lu|",
                        (unsigned long)chunkIndex_, (unsigned long)total_);
    if (hlen <= 0 || size_t(hlen) >= fragmentBytes_) return p;  // Err via buildHeader
    p.header = true;
    p.headerBytes = size_t(hlen);
    size_t take = total_ - offset_;
    if (take > fragmentBytes_ - p.headerBytes) {
      take = fragmentBytes_ - p.headerBytes;
    }
    p.payload = json_ + offset_;
    p.payloadBytes = take;
    p.totalBytes = p.headerBytes + take;
  } else {
    size_t take = total_ - offset_;
    if (take > fragmentBytes_) take = fragmentBytes_;
    p.payload = json_ + offset_;
    p.payloadBytes = take;
    p.totalBytes = take;
  }
  pending_ = p;
  return p;
}

void TxPump::commit(bool sent, uint32_t durationUs) {
  commit(sent, durationUs, sent ? pending_.payloadBytes : 0);
}

void TxPump::commit(bool sent, uint32_t durationUs,
                    size_t actualPayloadBytes) {
  attempts_++;
  if (!sent) {
    stalls_++;  // nothing advanced; retried on the next eligible pass
    return;
  }
  if (actualPayloadBytes > pending_.payloadBytes) {
    actualPayloadBytes = pending_.payloadBytes;
  }
  fragments_++;
  bytes_ += uint32_t(actualPayloadBytes);
  if (pending_.header) headerPending_ = false;
  offset_ += actualPayloadBytes;

  if (durationUs >= kStallThresholdUs) {
    // The send blocked inside the library's TX-credit wait — back off.
    stalls_++;
    intervalUs_ *= 2;
    if (intervalUs_ > kMaxIntervalUs) intervalUs_ = kMaxIntervalUs;
    fastStreak_ = 0;
  } else if (++fastStreak_ >= kFastShrinkStreak) {
    intervalUs_ /= 2;
    if (intervalUs_ < kMinIntervalUs) intervalUs_ = kMinIntervalUs;
    fastStreak_ = 0;
  }

  if (!headerPending_ && offset_ >= total_) {
    active_ = false;  // whole chunk handed to the stack (awaiting SyncAck)
    done_ = true;
  }
}

TxPump::State TxPump::state(const TxPumpInputs& in) const {
  if (error_) return State::Err;
  if (!active_) return done_ ? State::Sent : State::Idle;
  if (!in.connected) return State::Blocked;
  if (!in.subscribed) return State::WaitingCccd;
  return fragments_ == 0 ? State::Queued : State::Sending;
}

const char* TxPump::stateName(const TxPumpInputs& in) const {
  switch (state(in)) {
    case State::Idle:
      return "idle";
    case State::Queued:
      return "queued";
    case State::Blocked:
      return "blocked";
    case State::WaitingCccd:
      return "waiting-cccd";
    case State::Sending:
      return "sending";
    case State::Sent:
      return "sent";
    case State::Err:
      return "err";
  }
  return "err";
}

int TxPump::buildHeader(char* out, size_t cap) {
  int hlen = snprintf(out, cap, "#%lu|%lu|", (unsigned long)chunkIndex_,
                      (unsigned long)total_);
  if (hlen <= 0 || size_t(hlen) >= fragmentBytes_) {
    error_ = true;  // defensive: header can never fit a fragment
    active_ = false;
    return -1;
  }
  return hlen;
}

}  // namespace ble
