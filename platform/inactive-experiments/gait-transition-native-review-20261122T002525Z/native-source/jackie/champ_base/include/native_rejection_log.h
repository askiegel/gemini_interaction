#pragma once
// Used only by the EXISTING background diagnostic worker, never by receive().
#include <command_watchdog.h>
#include <cerrno>
#include <cstdlib>
#include <cstdio>
#include <fcntl.h>
#include <iomanip>
#include <sstream>
#include <sys/stat.h>
#include <unistd.h>

namespace champ_guard {
inline std::string rejection_json(const RejectionEvidence &e, uint64_t dropped) {
  std::ostringstream s;
  s << "{\"version\":1,\"kind\":\"native_command_rejection\",\"reason\":\"invalid_command_or_deadline\""
    << ",\"event_id\":" << e.event_id << ",\"predicate\":\"" << e.predicate.data()
    << "\",\"operation\":" << unsigned(e.operation) << ",\"generation\":" << e.generation
    << ",\"sequence\":" << e.sequence << ",\"controller_session\":\"" << e.controller_session.data()
    << "\",\"host_boot_id\":\"" << e.host_boot_id.data() << "\",\"bridge_epoch\":\"" << e.bridge_epoch.data()
    << "\",\"issued_ns\":" << e.issued_ns << ",\"received_ns\":" << e.received_ns
    << ",\"evaluated_ns\":" << e.evaluated_ns << ",\"start_ns\":" << e.start_ns
    << ",\"deadline_ns\":" << e.deadline_ns << ",\"owner_generation\":" << e.owner_generation
    << ",\"owner_sequence\":" << e.owner_sequence << ",\"owner_start_ns\":" << e.owner_start_ns
    << ",\"owner_deadline_ns\":" << e.owner_deadline_ns << ",\"remaining_ns\":";
  if(e.remaining_valid) s << e.remaining_ns; else s << "null";
  const auto number=[&s](double v) { if(std::isfinite(v)) s << std::setprecision(17) << v; else s << "null"; };
  s << ",\"linear_x\":"; number(e.requested_velocity.x);
  s << ",\"linear_y\":"; number(e.requested_velocity.y);
  s << ",\"angular_z\":"; number(e.requested_velocity.yaw);
  s << ",\"dropped_events\":" << dropped << "}";
  return s.str();
}

class RejectionLog {
 public:
  explicit RejectionLog(std::string directory="") : directory_(std::move(directory)) {
    if(directory_.empty()) {
      const char *configured=std::getenv("NATIVE_REJECTION_DIAGNOSTIC_DIR");
      const char *home=std::getenv("HOME");
      if(configured && configured[0]=='/') directory_=configured;
      else if(home && home[0]=='/') directory_=std::string(home)+"/.local/state/jackie-native-diagnostics";
    }
  }
  bool append(const std::string &record) noexcept {
    try {
      if(directory_.empty() || record.size()>4096) return false;
      for(size_t i=1;i<=directory_.size();++i) {
        if(i!=directory_.size() && directory_[i]!='/') continue;
        const auto part=directory_.substr(0,i);
        if(::mkdir(part.c_str(),0700)!=0 && errno!=EEXIST) return false;
      }
      // Pin the first rejection of this controller lifetime outside the ring.
      if(!pinned_) {
        if(!write(directory_+"/first-rejection.json",record,false)) return false;
        pinned_=true;
      }
      const auto file=directory_+"/rejections.jsonl";
      struct stat st{};
      if(::stat(file.c_str(),&st)==0 && st.st_size+record.size()+1>1024*1024) {
        ::unlink((file+".2").c_str());
        if(::rename((file+".1").c_str(),(file+".2").c_str())!=0 && errno!=ENOENT) return false;
        if(::rename(file.c_str(),(file+".1").c_str())!=0) return false;
      }
      return write(file,record,true);
    } catch(...) { return false; }
  }
 private:
  std::string directory_;
  bool pinned_=false;
  static bool write(const std::string &path,const std::string &record,bool append) {
    int fd=::open(path.c_str(),O_WRONLY|O_CREAT|O_CLOEXEC|O_NOFOLLOW|(append?O_APPEND:O_TRUNC),0600);
    if(fd<0) return false;
    const std::string line=record+"\n"; size_t offset=0; bool ok=true;
    while(offset<line.size()) {
      auto n=::write(fd,line.data()+offset,line.size()-offset);
      if(n<0 && errno==EINTR) continue;
      if(n<=0) {ok=false; break;} offset+=size_t(n);
    }
    if(ok && ::fdatasync(fd)!=0) ok=false;
    if(::close(fd)!=0) ok=false;
    return ok;
  }
};
}
