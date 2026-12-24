#include "drive_diagnostics.hpp"
#include "gripper_io.hpp"
#include "teach_controller.hpp"
#include "status_snapshot.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <iostream>
#include <thread>
#include <vector>

teach::MotionEngine teach_engine;
taskb::GripperIO taskb_io;
std::atomic<bool> teach_parameters_ready{false};
bool flag_jiazhua=false,flag_xipan=false;
uint8_t part=0,part1=0;
extern General_6S* g_general_6s;

bool teach_cycle(General_6S* robot,const int actual[6],const uint16_t states[6],bool communication_ready,int targets[6]){
 teach::Frame measured{},target{};
 bool initialized=teach_parameters_ready.load(std::memory_order_acquire);
 bool enabled=initialized&&communication_ready;
 for(int j=0;j<6;++j){
  enabled=enabled&&((states[j]&0x006f)==0x0027);
  if(initialized){double degrees=0;robot->incToAngle(actual[j],degrees,j);measured[j]=degrees*3.14159265358979323846/180.;}
 }
 const uint64_t cycle_now=teach::monotonic_ns();
 auto sample=drive_diag::bus_sample;
 static uint64_t last_diag_ns=0;
 sample.monotonic_ns=cycle_now;sample.cycle_gap_ns=last_diag_ns?cycle_now-last_diag_ns:0;last_diag_ns=cycle_now;
 sample.initialized=initialized;sample.communication=communication_ready;sample.finite=true;
 for(int j=0;j<6;++j){sample.status[j]=states[j];sample.actual[j]=actual[j];if(!std::isfinite(measured[j]))sample.finite=false;}
 sample.ready=enabled&&sample.finite;
 drive_diag::recorder().record(sample);
 bool write=teach_engine.tick(measured,enabled,cycle_now,target);
 if(write)for(int j=0;j<6;++j)robot->angleToInc(target[j]*180./3.14159265358979323846,targets[j],j);
 return write;
}
#ifndef TEACH_CONTROL_PORT
#define TEACH_CONTROL_PORT 11101
#endif
#ifndef TEACH_UPLOAD_PORT
#define TEACH_UPLOAD_PORT 11100
#endif
namespace {
const uint32_t MAGIC=0x32424d45,VERSION=10;
const uint32_t STATUS=1,ARM=2,HEARTBEAT=3,STOP=4,UPLOAD=5;
const uint64_t INSTANCE=teach::monotonic_ns()^(uint64_t(getpid())<<32);
void put32(std::vector<uint8_t>& b,uint32_t v){for(int i=0;i<4;++i)b.push_back(uint8_t(v>>(i*8)));}
void put64(std::vector<uint8_t>& b,uint64_t v){for(int i=0;i<8;++i)b.push_back(uint8_t(v>>(i*8)));}
uint32_t get32(const uint8_t* b){uint32_t v=0;for(int i=0;i<4;++i)v|=uint32_t(b[i])<<(i*8);return v;}
uint64_t get64(const uint8_t* b){uint64_t v=0;for(int i=0;i<8;++i)v|=uint64_t(b[i])<<(i*8);return v;}
void putdouble(std::vector<uint8_t>& b,double v){uint64_t bits;std::memcpy(&bits,&v,8);put64(b,bits);}
double getdouble(const uint8_t* b){uint64_t bits=get64(b);double v;std::memcpy(&v,&bits,8);return v;}
bool read_exact(int fd,void* output,size_t size){auto* p=static_cast<uint8_t*>(output);while(size){ssize_t n=recv(fd,p,size,0);if(n<0&&errno==EINTR)continue;if(n<=0)return false;p+=n;size-=size_t(n);}return true;}
bool send_all(int fd,const void* input,size_t size){auto* p=static_cast<const uint8_t*>(input);while(size){ssize_t n=send(fd,p,size,MSG_NOSIGNAL);if(n<0&&errno==EINTR)continue;if(n<=0)return false;p+=n;size-=size_t(n);}return true;}
void timeouts(int fd,int milliseconds){timeval value{milliseconds/1000,(milliseconds%1000)*1000};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&value,sizeof(value));setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&value,sizeof(value));}
int listener(uint16_t port,bool loopback){int fd=socket(AF_INET,SOCK_STREAM,0);int one=1;setsockopt(fd,SOL_SOCKET,SO_REUSEADDR,&one,sizeof(one));sockaddr_in addr{};addr.sin_family=AF_INET;addr.sin_port=htons(port);addr.sin_addr.s_addr=htonl(loopback?INADDR_LOOPBACK:INADDR_ANY);if(fd<0||bind(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))<0||listen(fd,8)<0){std::cerr<<"Listener failed on "<<port<<": "<<strerror(errno)<<std::endl;if(fd>=0)close(fd);return -1;}std::cout<<"TEACH10 listening "<<(loopback?"127.0.0.1:":"0.0.0.0:")<<port<<std::endl;return fd;}
std::vector<uint8_t> status_payload(uint32_t code){
 auto s=teach::status_snapshot(teach_engine);code=teach::status_reply_code(code,s);std::vector<uint8_t> b;b.reserve(176);put32(b,code);put32(b,0);
 for(uint64_t v:{INSTANCE,s.epoch,s.accepted,s.completed,s.ticks,s.sensor_ns,teach::monotonic_ns()})put64(b,v);
 for(uint32_t v:{s.flags,s.fault,s.index,s.total})put32(b,v);
 for(double q:s.actual)putdouble(b,q);for(double q:s.command)putdouble(b,q);return b;
}
bool reply(int fd,uint32_t op,uint64_t id,uint32_t code){auto body=status_payload(code);std::vector<uint8_t> header;put32(header,MAGIC);put32(header,VERSION);put32(header,op|0x80000000);put32(header,uint32_t(body.size()));put64(header,id);return send_all(fd,header.data(),header.size())&&send_all(fd,body.data(),body.size());}
void handle_control(int fd){
 uint8_t h[24];if(!read_exact(fd,h,sizeof(h)))return;
 uint32_t op=get32(h+8),size=get32(h+12);uint64_t id=get64(h+16);
 if(get32(h)!=MAGIC||get32(h+4)!=VERSION||size>16)return;
 uint8_t payload[16]{};if(size&&!read_exact(fd,payload,size))return;
 uint32_t code=1;
 if(op==STATUS&&size==0)code=0;
 else if(op==STOP&&size==0){teach_engine.stop();code=0;}
 else if((op==ARM||op==HEARTBEAT)&&size==16){uint64_t owner=get64(payload),epoch=get64(payload+8);bool ok=op==ARM?teach_engine.arm(owner,epoch,teach::monotonic_ns()):teach_engine.heartbeat(owner,epoch,teach::monotonic_ns());code=ok?0:2;}
 reply(fd,op,id,code);
}
void handle_upload(int fd){
 uint8_t h[24];if(!read_exact(fd,h,sizeof(h)))return;
 uint32_t op=get32(h+8),size=get32(h+12);uint64_t id=get64(h+16);
 if(get32(h)!=MAGIC||get32(h+4)!=VERSION||op!=UPLOAD||size<24||size>24+teach::MAX_FRAMES*48)return;
 std::vector<uint8_t> payload(size);if(!read_exact(fd,payload.data(),size))return;
 uint64_t owner=get64(payload.data()),epoch=get64(payload.data()+8);uint32_t count=get32(payload.data()+16);
 if(get32(payload.data()+20)!=0||count>teach::MAX_FRAMES||size!=24+uint64_t(count)*48){reply(fd,op,id,1);return;}
 std::vector<teach::Frame> frames(count);
 for(size_t i=0;i<count;++i)for(size_t j=0;j<6;++j)frames[i][j]=getdouble(payload.data()+24+i*48+j*8);
 bool accepted=teach_engine.submit(owner,epoch,id,frames,teach::monotonic_ns());
 if(!reply(fd,op,id,accepted?0:4)&&accepted)teach_engine.stop(teach::WATCHDOG);
}
void rpc_server(uint16_t port,bool upload){int listen_fd=listener(port,true);if(listen_fd<0)return;while(true){int fd=accept(listen_fd,nullptr,nullptr);if(fd<0){if(errno==EINTR)continue;break;}timeouts(fd,upload?3000:250);if(upload)handle_upload(fd);else handle_control(fd);close(fd);}close(listen_fd);}

}

#ifndef TEACH_IO_PORT
#define TEACH_IO_PORT 11102
#endif
namespace {
void io_reply(int fd,uint32_t op,uint64_t id,uint32_t code){
 auto s=taskb_io.state(teach_engine);std::vector<uint8_t> b;
 for(uint32_t v:{code,s.enabled,s.mask,s.flags})put32(b,v);
 for(uint64_t v:{s.sensor,teach::monotonic_ns(),s.accepted,s.applied})put64(b,v);
 for(uint32_t v:{s.terminal,s.msc,s.output,s.error})put32(b,v);
 std::vector<uint8_t> h;put32(h,0x354f4947);put32(h,1);put32(h,op|0x80000000);put32(h,b.size());put64(h,id);
 send_all(fd,h.data(),h.size());send_all(fd,b.data(),b.size());
}
void taskb_io_server(){
 int listen_fd=listener(TEACH_IO_PORT,true);if(listen_fd<0)return;
 while(true){
  int fd=accept(listen_fd,nullptr,nullptr);if(fd<0){if(errno==EINTR)continue;break;}timeouts(fd,250);
  uint8_t h[24],body[32]{};
  if(!read_exact(fd,h,24)){close(fd);continue;}
  uint32_t op=get32(h+8),size=get32(h+12);uint64_t id=get64(h+16);
  if(get32(h)!=0x354f4947||get32(h+4)!=1||size>32||!id){close(fd);continue;}
  if(size&&!read_exact(fd,body,size)){close(fd);continue;}
  uint32_t code=1;
  if(op==1&&size==0)code=0;
  else if(op==2&&size==32&&get32(body+28)==0){
   code=taskb_io.submit(teach_engine,get64(body),get64(body+8),id,get32(body+16),get32(body+20),get32(body+24),teach::monotonic_ns())?0:2;
  }
  io_reply(fd,op,id,code);close(fd);
 }
 close(listen_fd);
}
}

int start_roscomm(){
 std::cout<<"TEACH10-100deg SPEED075 SNAPSHOTFIX controller: max 100 degrees per joint per trajectory; default DISARMED; legacy ports 11000/11002/11004/11005 disabled."<<std::endl;
 std::thread control([]{rpc_server(TEACH_CONTROL_PORT,false);}),upload([]{rpc_server(TEACH_UPLOAD_PORT,true);});
 std::thread taskb_io_thread(taskb_io_server);
 control.join();upload.join();taskb_io_thread.join();return 0;
}
