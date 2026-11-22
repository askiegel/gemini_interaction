// Controller-local receipt watchdog. No ROS, actuator, or transport I/O.
#pragma once
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <utility>

namespace champ_guard {
constexpr int64_t kReceiptTimeoutNs = 250000000; // Packet admission remains unchanged.
constexpr int64_t kHeartbeatWatchdogNs = 500000000; // Supervised command heartbeat expiry.
constexpr int64_t kMaximumDurationNs = 2000000000; // Existing Bridge ceiling.
enum Operation : uint8_t { Sync=0, Start=1, Heartbeat=2, Stop=3, Emergency=4, GuidedHandoff=5 };
struct Velocity { double x=0, y=0, yaw=0; };
struct Packet {
  uint8_t operation=Sync;
  std::string controller_session, host_boot_id, bridge_epoch;
  uint64_t generation=0, sequence=0;
  int64_t issued_ns=0, start_ns=0, deadline_ns=0;
  Velocity velocity;
  uint64_t previous_generation=0;
  int64_t source_stamp_ns=0;
  std::string guidance_scope, producer_session;
};
// Diagnostic evidence has no authority and never feeds the state machine.
struct RetirementEvidence {
  uint64_t event_id=0, generation=0, sequence=0;
  int64_t at_ns=0, start_ns=0, deadline_ns=0, issued_ns=0, received_ns=0;
  Velocity before_velocity;
  std::array<char,65> bridge_epoch{}, reason{};
  std::array<char,33> context{};
};
// A value copy made only on the existing invalid-command rejection branch.
struct RejectionEvidence {
  uint64_t event_id=0, generation=0, sequence=0;
  uint64_t owner_generation=0, owner_sequence=0;
  uint8_t operation=0;
  int64_t issued_ns=0, received_ns=0, evaluated_ns=0, start_ns=0, deadline_ns=0;
  int64_t remaining_ns=0;
  int64_t owner_deadline_ns=0, owner_start_ns=0;
  bool remaining_valid=false;
  Velocity requested_velocity;
  std::array<char,65> controller_session{}, host_boot_id{}, bridge_epoch{}, predicate{};
};
class Watchdog {
 public:
  const std::string controller_session, host_boot_id;
  std::string bridge_epoch, reason="not_synchronized";
  uint64_t generation=0, sequence=0;
  int64_t deadline_ns=0, evaluated_ns=0;
  bool synchronized=false, active=false;
  Packet last_request;
  bool last_request_accepted=false;
  Velocity velocity;
  Watchdog(std::string session, std::string boot)
      : controller_session(std::move(session)), host_boot_id(std::move(boot)) {}
  // Single ROS callback-group producer, one background diagnostic consumer.
  // Fixed storage; no logging, locks, allocation or waits in the control path.
  bool take_retirement(RetirementEvidence &out) {
    const auto tail=retirement_tail_.load(std::memory_order_relaxed);
    if(tail==retirement_head_.load(std::memory_order_acquire)) return false;
    out=retirement_events_[tail];
    retirement_tail_.store((tail+1)%retirement_events_.size(),std::memory_order_release);
    return true;
  }
  uint64_t dropped_retirements() const { return retirement_dropped_.load(std::memory_order_relaxed); }
  bool take_rejection(RejectionEvidence &out) {
    const auto tail=rejection_tail_.load(std::memory_order_relaxed);
    if(tail==rejection_head_.load(std::memory_order_acquire)) return false;
    out=rejections_[tail];
    rejection_tail_.store((tail+1)%rejections_.size(),std::memory_order_release);
    return true;
  }
  uint64_t dropped_rejections() const { return rejection_dropped_.load(std::memory_order_relaxed); }
  void zero(const std::string &why, const char *context="guarded_receive", int64_t diagnostic_ns=-1,
            const RetirementEvidence *retiring_owner=nullptr) {
    if(active) record_retirement(why,context,diagnostic_ns<0 ? evaluated_ns : diagnostic_ns,retiring_owner);
    active=false; guided_=false; velocity={}; reason=why; revoked_at_ns_=evaluated_ns; // Generation floor is never reset.
  }
  void tick(int64_t now, const char *context="control_tick") {
    if(now<0 || now<evaluated_ns) { zero("monotonic_clock_regressed",context,now); fault_=true; return; }
    evaluated_ns=now;
    if(active) {
      const bool receipt_first=deadline_ns-issued_ns_>kHeartbeatWatchdogNs;
      // Report the first expired bound, even when evaluation was delayed.
      if((now-issued_ns_>=kHeartbeatWatchdogNs || now-received_ns_>=kHeartbeatWatchdogNs) && receipt_first) zero("command_receipt_expired",context,now);
      else if(now>=deadline_ns) zero("command_deadline_expired",context,now);
    }
  }
  bool legacy_twist(const Velocity &v, bool other_axes_zero, int64_t now) {
    tick(now,"legacy_receive_tick");
    if(is_zero(v) && other_axes_zero) { zero("legacy_emergency_gait_zero","legacy_twist",now); return true; }
    reason="legacy_nonzero_twist_refused"; return false;
  }
  void refuse_body_pose() { reason="independent_body_pose_refused"; }
  bool receive(const Packet &p, int64_t now) {
    const auto previous_operation=last_request.operation;
    const bool previous_accepted=last_request_accepted;
    tick(now,"guarded_receive_tick"); last_request=p; last_request_accepted=false;
    auto refuse=[this](const char *why) { reason=why; return false; };
    if(fault_) return refuse("monotonic_clock_fault");
    if(p.controller_session!=controller_session || p.host_boot_id!=host_boot_id)
      return refuse("controller_or_host_session_mismatch");
    if(p.operation==Emergency) {
      RetirementEvidence retiring_owner;
      if(active) snapshot_retiring_owner(retiring_owner);
      if(p.bridge_epoch==bridge_epoch && p.generation>generation) generation=p.generation;
      if(generation>highest_generation_) highest_generation_=generation;
      zero("emergency_gait_zero","guarded_receive",-1,&retiring_owner); return last_request_accepted=true;
    }
    if(!identifier(p.bridge_epoch) || p.issued_ns<0 || p.issued_ns>now ||
       now-p.issued_ns>=kReceiptTimeoutNs) return refuse("invalid_or_expired_packet");
    if(p.operation==Sync) {
      if(active) return refuse("sync_while_active");
      if(p.generation || p.sequence || p.start_ns || p.deadline_ns || !is_zero(p.velocity))
        return refuse("invalid_sync");
      if(retired_epochs_.count(p.bridge_epoch)) return refuse("retired_bridge_epoch");
      if(p.bridge_epoch!=bridge_epoch) {
        if(retired_epochs_.size()>=64) return refuse("epoch_history_exhausted");
        if(!bridge_epoch.empty()) retired_epochs_.insert(bridge_epoch);
        bridge_epoch=p.bridge_epoch; generation=sequence=highest_generation_=0;
      }
      synchronized=true; zero("synchronized_zero"); return last_request_accepted=true;
    }
    if(!synchronized || p.bridge_epoch!=bridge_epoch) return refuse("bridge_epoch_mismatch");
    if(p.operation==Stop) {
      if(p.generation==0 || p.sequence==0 || p.generation<generation ||
         (active && p.generation!=generation) ||
         (p.generation==generation && p.sequence<=sequence) || !is_zero(p.velocity))
        return refuse("stale_or_invalid_scoped_stop");
      RetirementEvidence retiring_owner;
      if(active) snapshot_retiring_owner(retiring_owner);
      generation=p.generation;
      if(generation>highest_generation_) highest_generation_=generation;
      sequence=p.sequence; zero("scoped_gait_zero","guarded_receive",-1,&retiring_owner); return last_request_accepted=true;
    }
    if(p.operation==GuidedHandoff) {
      if(p.generation<=highest_generation_) return refuse("retired_or_duplicate_handoff");
      highest_generation_=p.generation;
      // Explicit prototype: same CHAMP velocity output; no gait/controller added.
      if(!identifier(p.guidance_scope)||!identifier(p.producer_session)||p.source_stamp_ns<=0)
        return refuse("guided_evidence_identity_missing");
      if(p.previous_generation!=generation||p.generation<=generation||p.sequence!=1)
        return refuse("guided_predecessor_or_generation_mismatch");
      if(active) {
        if(!guided_||p.guidance_scope!=guidance_scope_||p.producer_session!=producer_session_||
           p.source_stamp_ns<=source_stamp_ns_)
          return refuse("guided_scope_or_source_not_advancing");
      } else if(previous_operation!=Stop||!previous_accepted||p.start_ns<=revoked_at_ns_) {
        return refuse("guided_start_requires_current_scoped_stop");
      }
      if(p.guidance_scope==guidance_scope_ && p.producer_session==producer_session_ &&
         p.source_stamp_ns<=source_stamp_ns_) return refuse("guided_source_not_advancing");
      if(!std::isfinite(p.velocity.x)||!std::isfinite(p.velocity.yaw)||p.velocity.y!=0||
         p.velocity.x<0||p.velocity.x>.15||std::abs(p.velocity.yaw)>.4||is_zero(p.velocity)||
         p.start_ns<0||p.start_ns>p.issued_ns||p.deadline_ns<=now||
         p.deadline_ns-p.start_ns>1000000000)
        return refuse("invalid_guided_velocity_or_deadline");
      // The Bridge must clamp deadline to original evidence/authority expiry.
      // Native enforces the immutable result independently of future heartbeats.
      generation=p.generation;highest_generation_=generation;sequence=p.sequence;
      start_ns_=p.start_ns;deadline_ns=p.deadline_ns;velocity=p.velocity;
      active=true;guided_=true;guided_previous_generation_=p.previous_generation;guidance_scope_=p.guidance_scope;
      producer_session_=p.producer_session;source_stamp_ns_=p.source_stamp_ns;
      issued_ns_=p.issued_ns;received_ns_=now;reason="guided_segment_active";
      return last_request_accepted=true;
    }
    if(p.operation!=Start && p.operation!=Heartbeat) return refuse("invalid_operation");
    // An attempted START is single-use even when refused while another command
    // is active. It cannot turn into a delayed dispatch after that command stops.
    if(p.operation==Start && p.generation>0) {
      if(p.generation<=highest_generation_) return refuse("retired_or_duplicate_start");
      highest_generation_=p.generation;
    }
    if(p.generation==0 || p.sequence==0 || !(valid(p.velocity) || (p.operation==Heartbeat && guided_ && valid_guided(p.velocity))) || is_zero(p.velocity) ||
       p.start_ns<0 || p.start_ns>p.issued_ns || p.deadline_ns<=p.start_ns ||
       p.deadline_ns-p.start_ns>kMaximumDurationNs || now>=p.deadline_ns) {
      record_rejection(p,now); // Before zero/STOP can replace last_request/reason.
      if(p.generation==generation) zero("invalid_active_command");
      return refuse("invalid_command_or_deadline");
    }
    if(p.operation==Start) {
      if(active) return refuse("command_owner_busy");
      if(p.start_ns<=revoked_at_ns_) return refuse("command_predates_revocation");
      if(p.generation<=generation || p.sequence!=1) return refuse("retired_or_invalid_generation");
      generation=p.generation; sequence=1; start_ns_=p.start_ns; deadline_ns=p.deadline_ns;
      velocity=p.velocity; active=true;
    } else {
      if(!active || p.generation!=generation) return refuse("retired_or_unknown_generation");
      if(p.sequence<=sequence) return refuse("duplicate_or_regressed_sequence");
      if(guided_ && (p.guidance_scope!=guidance_scope_ || p.producer_session!=producer_session_ ||
          p.source_stamp_ns!=source_stamp_ns_ || p.previous_generation!=guided_previous_generation_)) {
        zero("heartbeat_mutated_guidance"); return refuse("heartbeat_mutated_guidance");
      }
      if(p.start_ns!=start_ns_ || p.deadline_ns!=deadline_ns ||
         p.velocity.x!=velocity.x || p.velocity.y!=velocity.y || p.velocity.yaw!=velocity.yaw ||
         p.issued_ns<=issued_ns_) {
        zero("heartbeat_mutated_command"); return refuse("heartbeat_mutated_command");
      }
      sequence=p.sequence;
    }
    issued_ns_=p.issued_ns; received_ns_=now; reason="command_active";
    return last_request_accepted=true;
  }
  static bool is_zero(const Velocity &v) { return v.x==0 && v.y==0 && v.yaw==0; }
 private:
  bool guided_=false;
  uint64_t guided_previous_generation_=0;
  int64_t source_stamp_ns_=0;
  std::string guidance_scope_, producer_session_;
  std::array<RejectionEvidence,17> rejections_{}; // 16 queued; drop, never overwrite.
  std::atomic<unsigned> rejection_head_{0}, rejection_tail_{0};
  std::atomic<uint64_t> rejection_dropped_{0};
  uint64_t rejection_serial_=0;
  static const char *invalid_velocity_predicate(const Velocity &v) noexcept {
    return !std::isfinite(v.x) ? "velocity_x_nonfinite" : !std::isfinite(v.y) ? "velocity_y_nonfinite" :
      !std::isfinite(v.yaw) ? "velocity_yaw_nonfinite" : std::abs(v.x)>.50 ? "velocity_x_limit" :
      std::abs(v.y)>.10 ? "velocity_y_limit" : std::abs(v.yaw)>1.0 ? "velocity_yaw_limit" :
      "nonzero_axis_count_not_one";
  }
  void record_rejection(const Packet &p, int64_t now) noexcept {
    const auto id=++rejection_serial_;
    const auto head=rejection_head_.load(std::memory_order_relaxed);
    const auto next=(head+1)%rejections_.size();
    if(next==rejection_tail_.load(std::memory_order_acquire)) {
      rejection_dropped_.fetch_add(1,std::memory_order_relaxed); return;
    }
    auto &e=rejections_[head]; e={};
    e.event_id=id; e.operation=p.operation; e.generation=p.generation; e.sequence=p.sequence;
    e.owner_generation=generation; e.owner_sequence=sequence;
    e.owner_deadline_ns=deadline_ns; e.owner_start_ns=start_ns_;
    e.issued_ns=p.issued_ns; e.received_ns=now; e.evaluated_ns=evaluated_ns;
    e.start_ns=p.start_ns; e.deadline_ns=p.deadline_ns; e.requested_velocity=p.velocity;
    e.remaining_valid=p.deadline_ns>=0 && now>=0;
    if(e.remaining_valid) e.remaining_ns=p.deadline_ns-now; // No signed overflow.
    diagnostic_copy(e.controller_session,p.controller_session.c_str());
    diagnostic_copy(e.host_boot_id,p.host_boot_id.c_str());
    diagnostic_copy(e.bridge_epoch,p.bridge_epoch.c_str());
    // Diagnose the FIRST failed operand in the unchanged short-circuit order.
    const char *why=p.generation==0 ? "generation_zero" : p.sequence==0 ? "sequence_zero" :
      !valid(p.velocity) ? invalid_velocity_predicate(p.velocity) : is_zero(p.velocity) ? "velocity_zero" :
      p.start_ns<0 ? "start_negative" : p.start_ns>p.issued_ns ? "start_after_issue" :
      p.deadline_ns<=p.start_ns ? "deadline_not_after_start" :
      p.deadline_ns-p.start_ns>kMaximumDurationNs ? "duration_exceeds_maximum" :
      now>=p.deadline_ns ? "receipt_at_or_after_deadline" : "unknown";
    diagnostic_copy(e.predicate,why);
    rejection_head_.store(next,std::memory_order_release);
  }
  static_assert(std::atomic<unsigned>::is_always_lock_free,"Diagnostics require lock-free queue indices");
  static_assert(std::atomic<uint64_t>::is_always_lock_free,"Diagnostics require lock-free counters");
  std::array<RetirementEvidence,32> retirement_events_{};
  std::atomic<unsigned> retirement_head_{0}, retirement_tail_{0};
  std::atomic<uint64_t> retirement_dropped_{0};
  uint64_t retirement_serial_=0;
  template<size_t N> static void diagnostic_copy(std::array<char,N> &to,const char *from) {
    size_t i=0;for(;i+1<N && from[i];++i) to[i]=from[i];to[i]=0;
  }
  // Existing mutually-exclusive callbacks own this snapshot. The async
  // consumer only sees its value-copy after the queue's release publication.
  // Capture before STOP/EMERGENCY mutate generation or sequence; all native
  // decisions and assignments below those capture sites retain their order.
  void snapshot_retiring_owner(RetirementEvidence &e) const {
    e={};e.generation=generation;e.sequence=sequence;
    e.start_ns=start_ns_;e.deadline_ns=deadline_ns;e.issued_ns=issued_ns_;e.received_ns=received_ns_;
    e.before_velocity=velocity;diagnostic_copy(e.bridge_epoch,bridge_epoch.c_str());
  }
  void record_retirement(const std::string &why,const char *context,int64_t at,
                         const RetirementEvidence *retiring_owner) {
    const auto id=++retirement_serial_;
    const auto head=retirement_head_.load(std::memory_order_relaxed);
    const auto next=(head+1)%retirement_events_.size();
    if(next==retirement_tail_.load(std::memory_order_acquire)) {
      retirement_dropped_.fetch_add(1,std::memory_order_relaxed);return;
    }
    auto &e=retirement_events_[head];
    if(retiring_owner) e=*retiring_owner;else snapshot_retiring_owner(e);
    e.event_id=id;e.at_ns=at;
    diagnostic_copy(e.reason,why.c_str());diagnostic_copy(e.context,context);
    retirement_head_.store(next,std::memory_order_release);
  }
  static bool valid_guided(const Velocity &v) {
    return std::isfinite(v.x) && std::isfinite(v.yaw) && v.y==0 &&
      v.x>=0 && v.x<=.15 && std::abs(v.yaw)<=.4 && !is_zero(v);
  }
  bool fault_=false;
  uint64_t highest_generation_=0;
  int64_t issued_ns_=0, received_ns_=0, start_ns_=0, revoked_at_ns_=0;
  std::set<std::string> retired_epochs_;
  static bool identifier(const std::string &s) {
    if(s.empty() || s.size()>64) return false;
    for(char c:s) if(!((c>='a'&&c<='z')||(c>='A'&&c<='Z')||(c>='0'&&c<='9')||c=='-')) return false;
    return true;
  }
  static bool valid(const Velocity &v) {
    return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.yaw) &&
      std::abs(v.x)<=.50 && std::abs(v.y)<=.10 && std::abs(v.yaw)<=1.0 &&
      ((v.x!=0)+(v.y!=0)+(v.yaw!=0))==1;
  }
};
} // namespace champ_guard
