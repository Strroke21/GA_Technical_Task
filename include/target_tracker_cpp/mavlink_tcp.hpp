#pragma once
#include <ardupilotmega/mavlink.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <poll.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <array>
namespace target_tracker {
inline double monotonicNow() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
struct Telemetry {
  uint8_t system=0,component=0; uint32_t mode=0;
  double heartbeatTime=0,altTime=0,pitchTime=0,positionTime=0;
  std::optional<double> altitude,pitch; std::optional<std::array<double,3>> position;
  bool fresh(double now,double timeout) const {
    return system && altitude && pitch && now-heartbeatTime<timeout && now-altTime<timeout && now-pitchTime<timeout;
  }
};
// One I/O thread parses all messages. No competing blocking recv_match calls.
class MavlinkTcp {
  int fd_=-1; std::atomic<bool> running_{false}; std::thread thread_;
  mutable std::mutex mutex_;Telemetry telemetry_;
  std::deque<std::array<uint16_t,4>> commands_;
  bool enabled_;int rate_;uint8_t source_;bool applied_=false;
  void sendMessage(const mavlink_message_t &message) {
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN]; auto len=mavlink_msg_to_send_buffer(bytes,&message);
    size_t off=0;
    while(off<len && running_) {
      pollfd p{fd_,POLLOUT,0};if(::poll(&p,1,200)<=0){running_=false;return;}
      auto n=::send(fd_,bytes+off,len-off,MSG_NOSIGNAL);
      if(n<=0){running_=false;return;}off+=static_cast<size_t>(n);
    }
  }
  void sendRc(const std::array<uint16_t,4>&ch,const Telemetry&t) {
    mavlink_message_t m{};
    mavlink_msg_rc_channels_override_pack(source_,MAV_COMP_ID_MISSIONPLANNER,&m,t.system,t.component,
      ch[0],ch[1],ch[2],ch[3],UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,
      UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX);
    sendMessage(m);
  }
  void handle(const mavlink_message_t&m) {
    std::lock_guard<std::mutex> lock(mutex_);auto &t=telemetry_;double now=monotonicNow();
    if(m.msgid==MAVLINK_MSG_ID_HEARTBEAT) {
      mavlink_heartbeat_t h{};mavlink_msg_heartbeat_decode(&m,&h);
      if(h.autopilot==MAV_AUTOPILOT_INVALID || (t.system && t.system!=m.sysid))return;
      t.system=m.sysid;t.component=m.compid;t.mode=h.custom_mode;t.heartbeatTime=now;return;
    }
    if(!t.system || m.sysid!=t.system)return;
    if(m.msgid==MAVLINK_MSG_ID_TERRAIN_REPORT){mavlink_terrain_report_t v{};mavlink_msg_terrain_report_decode(&m,&v);if(std::isfinite(v.current_height)){t.altitude=v.current_height;t.altTime=now;}}
    if(m.msgid==MAVLINK_MSG_ID_ATTITUDE){mavlink_attitude_t v{};mavlink_msg_attitude_decode(&m,&v);if(std::isfinite(v.pitch)){t.pitch=v.pitch;t.pitchTime=now;}}
    if(m.msgid==MAVLINK_MSG_ID_LOCAL_POSITION_NED){mavlink_local_position_ned_t v{};mavlink_msg_local_position_ned_decode(&m,&v);if(std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z)){t.position=std::array<double,3>{v.x,v.y,v.z};t.positionTime=now;}}
  }
  void run() {
    mavlink_message_t message{};mavlink_status_t status{};bool requested=false;
    while(running_) {
      pollfd p{fd_,POLLIN,0};int ready=::poll(&p,1,20);
      if(ready<0 || (p.revents&(POLLERR|POLLHUP|POLLNVAL))){running_=false;break;}
      if(ready>0 && (p.revents&POLLIN)) {
        uint8_t buffer[4096];auto n=::recv(fd_,buffer,sizeof(buffer),0);
        if(n<=0){running_=false;break;}
        for(ssize_t i=0;i<n;++i)if(mavlink_parse_char(MAVLINK_COMM_0,buffer[i],&message,&status))handle(message);
      }
      auto t=snapshot();
      if(t.system && !requested){mavlink_message_t m{};mavlink_msg_request_data_stream_pack(source_,MAV_COMP_ID_MISSIONPLANNER,&m,t.system,t.component,MAV_DATA_STREAM_ALL,static_cast<uint16_t>(rate_),1);sendMessage(m);requested=true;}
      std::deque<std::array<uint16_t,4>> q;
      {std::lock_guard<std::mutex> lock(mutex_);q.swap(commands_);}
      if(enabled_ && t.system)for(const auto&ch:q) {
        const bool release=ch==std::array<uint16_t,4>{0,0,0,0};
        if(release || t.fresh(monotonicNow(),2.0)){sendRc(ch,t);applied_=!release;}
      }
      if(applied_ && !t.fresh(monotonicNow(),2.0)){sendRc({0,0,0,0},t);applied_=false;}
    }
  }
public:
  MavlinkTcp(const std::string&host,int port,bool enabled,int rate,int source):enabled_(enabled),rate_(rate),source_(static_cast<uint8_t>(source)) {
    fd_=::socket(AF_INET,SOCK_STREAM,0);if(fd_<0)throw std::runtime_error("Cannot open socket");
    sockaddr_in address{};address.sin_family=AF_INET;address.sin_port=htons(static_cast<uint16_t>(port));
    if(::inet_pton(AF_INET,host.c_str(),&address.sin_addr)!=1 || ::connect(fd_,reinterpret_cast<sockaddr*>(&address),sizeof(address))<0){::close(fd_);fd_=-1;throw std::runtime_error("Cannot connect to MAVLink TCP IPv4 endpoint");}
    running_=true;thread_=std::thread(&MavlinkTcp::run,this);
  }
  ~MavlinkTcp(){running_=false;if(fd_>=0)::shutdown(fd_,SHUT_RDWR);if(thread_.joinable())thread_.join();if(fd_>=0)::close(fd_);}
  Telemetry snapshot()const{std::lock_guard<std::mutex> lock(mutex_);return telemetry_;}
  bool connected()const{return running_;}
  void overrideRc(int roll,int pitch,int throttle,int yaw=UINT16_MAX){
    if(!enabled_)return;
    std::lock_guard<std::mutex>lock(mutex_);commands_.clear();commands_.push_back({static_cast<uint16_t>(roll),static_cast<uint16_t>(pitch),static_cast<uint16_t>(throttle),static_cast<uint16_t>(yaw)});
  }
  void release(){if(!enabled_)return;std::lock_guard<std::mutex>lock(mutex_);commands_.clear();commands_.push_back({0,0,0,0});}
};
}
