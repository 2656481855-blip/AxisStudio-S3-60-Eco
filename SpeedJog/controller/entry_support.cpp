#include "entry_support.hpp"
#include "speed_jog.hpp"
#include "power_service.hpp"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cerrno>
#include <climits>
#include <csignal>
#include <ctime>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/file.h>
#include <unistd.h>
#include <thread>
#include <chrono>
#include <pwd.h>
#include <dirent.h>
#include <string>
#include <fstream>
#include <sstream>
#include <array>

std::atomic<bool> teach_parameters_ready{false};
bool flag_jiazhua=false,flag_xipan=false;
uint8_t part=0,part1=0;
static startup::Outputs expected_io{};
static bool check_io=false;
const startup::Outputs *speed_expected_io(){return check_io?&expected_io:nullptr;}
static std::atomic<unsigned> startup_progress{0};
static std::atomic<std::uint64_t> idle_gap_us{0};
static std::atomic<unsigned> idle_gap_wc{0},idle_gap_count{0};
static std::atomic<unsigned> late_frames{0};
void speed_late_frame(){late_frames.fetch_add(1);}
void speed_idle_gap(std::uint64_t sample,unsigned wc){
    idle_gap_wc.store(wc);idle_gap_us.store(sample);idle_gap_count.fetch_add(1);
}
static std::atomic<std::uint64_t> feedback_sequence{0},feedback_us{0},feedback_age{0},feedback_period{0};
static std::atomic<std::uint32_t> feedback_complete_flags{0};
void speed_startup_feedback(const startup::FeedbackDiagnostic &sample){
    if(!sample.observed_us)return;
    feedback_sequence.fetch_add(1);
    feedback_us.store(sample.observed_us);feedback_age.store(sample.age_us);
    feedback_period.store(sample.period_us);feedback_complete_flags.store(sample.complete_flags);
    feedback_sequence.fetch_add(1);
}
static bool read_startup_feedback(startup::FeedbackDiagnostic &out){
    for(unsigned attempt=0;attempt<4;++attempt){
        const auto before=feedback_sequence.load();
        if(before&1)continue;
        const startup::FeedbackDiagnostic sample{feedback_us.load(),feedback_age.load(),feedback_period.load(),feedback_complete_flags.load()};
        if(before==feedback_sequence.load()){out=sample;return true;}
    }
    return false;
}
void speed_startup_progress(startup::Phase phase,startup::Issue issue){
    const unsigned previous=startup_progress.load(std::memory_order_relaxed);
    const unsigned old_phase=(previous>>8)&255;
    const unsigned failed_from=phase==startup::Phase::Blocked?
        (old_phase==unsigned(startup::Phase::Blocked)?previous>>16:old_phase):0;
    startup_progress.store((failed_from<<16)|(unsigned(phase)<<8)|unsigned(issue),std::memory_order_release);
}
static uint32_t operator_uid=0;
static int lock_fd=-1;

int start_roscomm(){return speed_jog_start_server(operator_uid);}
uint32_t speed_operator_uid(){return operator_uid;}
extern "C" uint64_t axis_clock_us(){
    timespec t{};
    if(clock_gettime(CLOCK_MONOTONIC,&t))return 0;
    return uint64_t(t.tv_sec)*1000000+uint64_t(t.tv_nsec)/1000;
}

static int write_fault_json(FILE *f,const SpeedJogStatus &s){
    return fprintf(f,"{\"fault_us\":%llu,\"fault_reason\":%d,\"fault_actual\":[%d,%d,%d,%d,%d,%d],\"fault_target\":[%d,%d,%d,%d,%d,%d]}\n",
        (unsigned long long)s.fault_us,s.fault_reason,
        s.fault_actual[0],s.fault_actual[1],s.fault_actual[2],s.fault_actual[3],s.fault_actual[4],s.fault_actual[5],
        s.fault_target[0],s.fault_target[1],s.fault_target[2],s.fault_target[3],s.fault_target[4],s.fault_target[5]);
}

void speed_status_writer(){
    uint64_t logged_fault=0,saved_fault=0;
    uint64_t logged_feedback=0;
    unsigned logged_gaps=0,logged_late=0;
    startup::FeedbackDiagnostic feedback{};
    unsigned previous=~0u;
    for(;;){
        const auto startup_state=startup_progress.load(std::memory_order_acquire);
        const auto startup_phase=(startup_state>>8)&255;
        const auto startup_issue=startup_state&255;
        const auto startup_failed_from=startup_state>>16;
        const bool startup_recoverable=startup_phase==unsigned(startup::Phase::Blocked)&&
            startup_issue==unsigned(startup::Issue::Feedback)&&startup_failed_from==unsigned(startup::Phase::Confirmed);
        read_startup_feedback(feedback);
        const auto late=late_frames.load();
        if(late!=logged_late){
            std::fprintf(stderr,"Same-cycle RX recovered: count=%u wc=24/24.\n",late);
            logged_late=late;
        }
        const auto gaps=idle_gap_count.load();
        if(gaps!=logged_gaps){
            std::fprintf(stderr,"Idle WKC hold: count=%u t=%llu wc=%u/24; motion session revoked.\n",
                         gaps,(unsigned long long)idle_gap_us.load(),idle_gap_wc.load());
            logged_gaps=gaps;
        }
        if(feedback.observed_us&&feedback.observed_us!=logged_feedback){
            std::fprintf(stderr,"Runtime feedback interrupted: t=%llu age_us=%llu period_us=%llu complete_flags=0x%x; explicit software reset requires fresh stable CSP feedback.\n",
                (unsigned long long)feedback.observed_us,(unsigned long long)feedback.age_us,
                (unsigned long long)feedback.period_us,unsigned(feedback.complete_flags));
            logged_feedback=feedback.observed_us;
        }
        if(startup_state!=previous){
            static constexpr const char *phases[]={"waiting for bus","checking standstill","fault reset sent, waiting for disabled","waiting for ready",
                "waiting for switched on and CSP","enable sent, unconfirmed","six axes confirmed in CSP","startup blocked"};
            static constexpr const char *issues[]={"none","time limit","communication","drive state",
                "position mismatch","mode mismatch","transmission"};
            std::fprintf(stderr,"Servo startup: %s (%s), t=%llu",
                phases[startup_phase],issues[startup_issue],(unsigned long long)axis_clock_us());
            if(startup_phase==unsigned(startup::Phase::Blocked))
                std::fprintf(stderr,", blocked at %s",phases[startup_failed_from]);
            std::fputc('\n',stderr);
            previous=startup_state;
        }
        SpeedJogStatus s{};
        if(speed_jog_read_status(&s)){
            // File I/O and formatting remain exclusively on this non-RT thread.
            // A restored lock has fault_us==0 and never invents a trigger record.
            if(s.fault_us&&s.fault_us!=logged_fault){
                write_fault_json(stdout,s);fflush(stdout);logged_fault=s.fault_us;
            }
            if(s.fault_us&&s.fault_us!=saved_fault){
                const int fault_fd=open("/run/axis-jog/fault.new",O_CREAT|O_WRONLY|O_TRUNC|O_CLOEXEC|O_NOFOLLOW,0644);
                if(fault_fd>=0){
                    fchmod(fault_fd,0644);
                    FILE *f=fdopen(fault_fd,"w");
                    if(f){
                        const bool written=write_fault_json(f,s)>0;
                        const bool closed=fclose(f)==0;
                        if(written&&closed&&rename("/run/axis-jog/fault.new","/run/axis-jog/fault.json")==0)
                            saved_fault=s.fault_us;
                    }else close(fault_fd);
                }
            }
            const int fd=open("/run/axis-jog/state.new",O_CREAT|O_WRONLY|O_TRUNC|O_CLOEXEC|O_NOFOLLOW,0644);
            if(fd>=0){
                fchmod(fd,0644);
                FILE *f=fdopen(fd,"w");
                if(f){
                    const bool power_clean=speed_power_phase()==int(power::Phase::Confirmed);
                    fprintf(f,"{\"version\":1,\"point_move\":true,\"program_move\":true,\"pid\":%d,\"sampled_us\":%llu,\"updated_us\":%llu,",
                        int(getpid()),(unsigned long long)s.sampled_us,(unsigned long long)axis_clock_us());
                    fprintf(f,"\"actual\":[%d,%d,%d,%d,%d,%d],",s.actual[0],s.actual[1],s.actual[2],s.actual[3],s.actual[4],s.actual[5]);
                    fprintf(f,"\"drive_states\":[%u,%u,%u,%u,%u,%u],",s.drive_states[0],s.drive_states[1],s.drive_states[2],s.drive_states[3],s.drive_states[4],s.drive_states[5]);
                    fprintf(f,"\"modes\":[%d,%d,%d,%d,%d,%d],",s.modes[0],s.modes[1],s.modes[2],s.modes[3],s.modes[4],s.modes[5]);
                    fprintf(f,"\"displays\":[%d,%d,%d,%d,%d,%d],",s.displays[0],s.displays[1],s.displays[2],s.displays[3],s.displays[4],s.displays[5]);
                    fprintf(f,"\"communication_ready\":%s,\"initialized\":%s,\"ready\":%s,\"locked\":%s,\"session\":%s,\"state\":%d,\"reason\":%d,",s.communication_ready?"true":"false",s.initialized?"true":"false",s.ready?"true":"false",s.locked?"true":"false",s.session?"true":"false",s.state,s.reason);
                    fprintf(f,"\"startup_phase\":%u,\"startup_issue\":%u,\"startup_failed_from\":%u,",
                        startup_phase,startup_issue,startup_failed_from);
                    fprintf(f,"\"runtime_reset_supported\":true,\"startup_recoverable\":%s,\"runtime_feedback_us\":%llu,\"runtime_feedback_age_us\":%llu,\"runtime_feedback_period_us\":%llu,\"runtime_feedback_complete_flags\":%u,",
                        startup_recoverable?"true":"false",(unsigned long long)feedback.observed_us,
                        (unsigned long long)feedback.age_us,(unsigned long long)feedback.period_us,unsigned(feedback.complete_flags));
                    fprintf(f,"\"power_phase\":%d,\"power_issue\":%d,",speed_power_phase(),speed_power_issue());
                    fprintf(f,"\"power_clean\":%s,\"preexisting_lock\":%s,\"preexisting_reason\":%d,",
                        power_clean?"true":"false",
                        speed_power_previous_lock()?"true":"false",speed_power_previous_reason());
                    fprintf(f,"\"fault_us\":%llu,\"fault_reason\":%d,\"fault_actual\":[%d,%d,%d,%d,%d,%d],\"fault_target\":[%d,%d,%d,%d,%d,%d]}\n",
                        (unsigned long long)s.fault_us,s.fault_reason,
                        s.fault_actual[0],s.fault_actual[1],s.fault_actual[2],s.fault_actual[3],s.fault_actual[4],s.fault_actual[5],
                        s.fault_target[0],s.fault_target[1],s.fault_target[2],s.fault_target[3],s.fault_target[4],s.fault_target[5]);
                    if(fclose(f)==0&&rename("/run/axis-jog/state.new","/run/axis-jog/state.json")==0)
                        speed_power_status_persisted(power_clean);
                }else close(fd);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

bool StartupEndpoints::record(const char *path){
    struct stat st{};
    if(size==4||lstat(path,&st)||!S_ISSOCK(st.st_mode)||st.st_uid)return false;
    owned[size++]={path,st.st_dev,st.st_ino};
    return true;
}
StartupEndpoints::~StartupEndpoints(){
    // Only on return from startup. Never remove endpoints left by another run.
    while(size){
        const auto &bound=owned[--size];
        struct stat st{};
        if(!lstat(bound.path,&st)&&S_ISSOCK(st.st_mode)&&!st.st_uid&&
           st.st_dev==bound.device&&st.st_ino==bound.inode)unlink(bound.path);
    }
}

static bool positive(const char *v,unsigned long limit,unsigned long &value){
    if(!v||!*v||std::strspn(v,"0123456789")!=std::strlen(v))return false;
    errno=0;char *end=nullptr;
    value=std::strtoul(v,&end,10);
    return !errno&&end&&!*end&&value>0&&value<=limit;
}

static bool read_expected(const char *path){
    // Older deployments can supply an additional comparison, never a fallback.
    const int seed=open(path,O_RDONLY|O_CLOEXEC|O_NOFOLLOW|O_NONBLOCK);
    if(seed<0)return false;
    struct stat st{};
    const auto now=std::time(nullptr);
    const bool ok=!fstat(seed,&st)&&S_ISREG(st.st_mode)&&st.st_size==18&&
        (st.st_uid==0||st.st_uid==operator_uid)&&!(st.st_mode&0022)&&
        now>=st.st_mtime&&now-st.st_mtime<=120&&read(seed,expected_io.data(),18)==18;
    close(seed);
    if(!ok)return false;
    for(unsigned i=2;i<8;++i)if(expected_io[i])return false;
    check_io=true;return true;
}

static bool no_controller(){
    DIR *dir=opendir("/proc");
    if(!dir)return false;
    bool vacant=true;
    for(;;){
        errno=0;
        const auto *d=readdir(dir);
        if(!d){if(errno)vacant=false;break;}
        unsigned long pid;
        if(!positive(d->d_name,INT_MAX,pid)||pid==unsigned(getpid()))continue;
        std::ifstream comm(std::string("/proc/")+d->d_name+"/comm");
        std::string name;
        if(!std::getline(comm,name)){
            struct stat info{};
            if(!fstatat(dirfd(dir),d->d_name,&info,AT_SYMLINK_NOFOLLOW)||errno!=ENOENT){
                vacant=false;break;
            }
            continue;
        }
        if(name=="test.out"||name=="axis_speed_jog"||name=="estun_teach_con"||
           name=="test_1.6.1_io_f"||name=="publish_sequenc"){
            vacant=false;break;
        }
    }
    closedir(dir);
    return vacant;
}

static bool clean_shutdown(const std::string &record,bool &was_locked,unsigned long &old_reason){
    if(record.find("\"power_clean\":true,")==std::string::npos||
       record.find("\"power_phase\":5,")==std::string::npos||
       record.find("\"power_issue\":0,")==std::string::npos)return false;
    constexpr auto marker="\"drive_states\":[";
    const auto begin=record.find(marker);
    if(begin==std::string::npos)return false;
    std::istringstream states(record.substr(begin+std::strlen(marker)));
    for(unsigned j=0;j<6;++j){
        unsigned sw;char separator;
        if(!(states>>sw>>separator)||sw>65535||(sw&0x4f)!=0x40||separator!=(j==5?']':','))return false;
    }
    if(record.find("\"preexisting_lock\":false,")!=std::string::npos){was_locked=false;old_reason=0;return true;}
    if(record.find("\"preexisting_lock\":true,")==std::string::npos)return false;
    was_locked=true;old_reason=7;
    constexpr auto reason_marker="\"preexisting_reason\":";
    const auto pos=record.find(reason_marker);
    if(pos!=std::string::npos){
        const auto first=pos+std::strlen(reason_marker),last=record.find_first_of(",}",first);
        unsigned long parsed;
        if(last!=std::string::npos&&positive(record.substr(first,last-first).c_str(),14,parsed))old_reason=parsed;
    }
    return true;
}

static bool read_previous_state(unsigned long &reason,bool &exists){
    exists=false;
    struct stat st{};
    constexpr auto file="/run/axis-jog/state.json";
    if(lstat(file,&st))return errno==ENOENT;
    if(!S_ISREG(st.st_mode)||st.st_uid||(st.st_mode&0022)||st.st_size<1||st.st_size>4096)
        return false;
    std::ifstream state(file);
    std::string record;
    if(!std::getline(state,record)||record.size()!=std::size_t(st.st_size-1)||
       record.find("\"session\":false,")==std::string::npos)return false;
    if(record.find("\"locked\":true,")!=std::string::npos){
        if(!reason){
            bool was_locked=true;unsigned long before_shutdown=7;
            if(clean_shutdown(record,was_locked,before_shutdown)){
                reason=was_locked?before_shutdown:0;exists=true;return true;
            }
            reason=7;
            const auto pos=record.find("\"reason\":");
            if(pos!=std::string::npos){
                const auto begin=pos+9,end=record.find_first_of(",}",begin);
                unsigned long saved=0;
                if(end!=std::string::npos&&positive(record.substr(begin,end-begin).c_str(),14,saved))
                    reason=saved;
            }
        }
    }else if(record.find("\"locked\":false,")==std::string::npos)return false;
    exists=true;
    return true;
}

static bool archive_stale_sockets(bool have_state){
    constexpr const char *names[]={"owner.sock","reset.sock","gripper.sock","servo-power.sock"};
    struct Candidate {const char *name=nullptr;struct stat before{};};
    std::array<Candidate,4> pending{};
    unsigned count=0;
    // These files can belong to a supervisor or contain a newer, incomplete
    // session snapshot. Do not infer they are harmless startup leftovers.
    for(auto name:{"state.new","fault.new"}){
        struct stat info{};
        const auto path=std::string("/run/axis-jog/")+name;
        if(!lstat(path.c_str(),&info)||errno!=ENOENT){
            std::fprintf(stderr,"Runtime recovery refused: %s exists or cannot be inspected.\n",name);
            return false;
        }
    }
    for(auto name:names){
        struct stat info{};
        const auto path=std::string("/run/axis-jog/")+name;
        if(lstat(path.c_str(),&info)){if(errno==ENOENT)continue;return false;}
        if(!S_ISSOCK(info.st_mode)||info.st_uid||info.st_nlink!=1){
            std::fprintf(stderr,"Runtime recovery refused: unexpected file at %s.\n",name);
            return false;
        }
        pending[count++]={name,info};
    }
    if(!count)return true;
    if(!have_state){
        std::fputs("Runtime recovery refused: leftover sockets without a valid inactive session record.\n",stderr);
        return false;
    }
    std::ifstream sockets("/proc/net/unix");
    std::string line;
    if(!std::getline(sockets,line)||line.find("Num")==std::string::npos||line.find("Inode")==std::string::npos)
        return false;
    while(std::getline(sockets,line)){
        std::istringstream row(line);
        std::array<std::string,7> columns;
        for(auto &column:columns)if(!(row>>column))return false;
        if(columns[0].size()<2||columns[0].back()!=':')return false;
        for(unsigned j=1;j<7;++j){
            const char *digits=j==6?"0123456789":"0123456789abcdefABCDEF";
            if(columns[j].empty()||std::strspn(columns[j].c_str(),digits)!=columns[j].size())return false;
        }
        std::string path;
        std::getline(row,path);
        const auto begin=path.find_first_not_of(" \t");
        if(begin!=std::string::npos)path.erase(0,begin);else path.clear();
        // A bound path in ANY kernel state is still owned, not only LISTEN.
        for(auto name:{"owner.sock","reset.sock","gripper.sock","servo-power.sock"}){
            if(path==std::string("/run/axis-jog/")+name){
                std::fprintf(stderr,"Runtime recovery refused: %s still has a kernel socket owner.\n",name);
                return false;
            }
        }
    }
    if(!sockets.eof()||sockets.bad())return false;
    for(unsigned j=0;j<count;++j){
        struct stat current{};
        const auto path=std::string("/run/axis-jog/")+pending[j].name;
        const auto &before=pending[j].before;
        if(lstat(path.c_str(),&current)||!S_ISSOCK(current.st_mode)||current.st_uid||
           current.st_dev!=before.st_dev||current.st_ino!=before.st_ino||current.st_nlink!=1)
            return false;
    }
    char archive[]="/run/axis-jog/recovered-XXXXXX";
    if(!mkdtemp(archive))return false; // root-owned 0700; no existing path overwritten
    for(unsigned j=0;j<count;++j){
        struct stat current{};
        const auto from=std::string("/run/axis-jog/")+pending[j].name;
        const auto to=std::string(archive)+"/"+pending[j].name;
        const auto &before=pending[j].before;
        if(lstat(from.c_str(),&current)||!S_ISSOCK(current.st_mode)||current.st_uid||
           current.st_dev!=before.st_dev||current.st_ino!=before.st_ino||
           rename(from.c_str(),to.c_str()))return false;
    }
    std::fprintf(stderr,"Archived %u inactive socket files to %s; previous state and fault lock preserved.\n",count,archive);
    return true;
}

static bool runtime_ready(unsigned long &reason){
    // Use the IPC's local accounts without loading a host-version NSS plugin
    // from this statically linked binary.
    auto *accounts=std::fopen("/etc/passwd","re");
    if(!accounts)return false;
    gid_t group=0;
    while(const auto *account=fgetpwent(accounts)){
        if(account->pw_uid==operator_uid){group=account->pw_gid;break;}
    }
    std::fclose(accounts);
    if(!group||group==gid_t(-1))return false;
    constexpr auto path="/run/axis-jog";
    if(!mkdir(path,0750)){
        if(chown(path,0,group)||chmod(path,0750))return false;
    }else if(errno!=EEXIST)return false;
    struct stat st{};
    if(lstat(path,&st)||!S_ISDIR(st.st_mode)||st.st_uid||st.st_gid!=group||
       (st.st_mode&0022))return false;
    lock_fd=open("/run/axis-jog/speed.lock",O_CREAT|O_WRONLY|O_CLOEXEC|O_NOFOLLOW|O_NONBLOCK,0600);
    if(lock_fd<0||fstat(lock_fd,&st)||!S_ISREG(st.st_mode)||st.st_uid||
       (st.st_mode&0022)||flock(lock_fd,LOCK_EX|LOCK_NB))return false;
    // The independent lifecycle service does not own EtherCAT. Its endpoint
    // may coexist with either a supervised or manually launched controller.
    struct stat service{};
    if(!lstat("/run/axis-jog/power.sock",&service)){
        if(!S_ISSOCK(service.st_mode)||service.st_uid||service.st_nlink!=1)return false;
    }else if(errno!=ENOENT)return false;
    // A previous software lock survives restart. An interrupted active session
    // cannot be treated as a completed shutdown. Never import its positions.
    bool have_state=false;
    return read_previous_state(reason,have_state)&&archive_stale_sockets(have_state);
}

int speed_entry(int argc,char **argv){
    if(argc==2&&!std::strcmp(argv[1],"--status")){
        std::puts("{\"app\":\"AxisSpeedJog\",\"protocol\":\"AxisJog/1\",\"driver\":\"SPEED075-IgH1.6\",\"joint_tcp_jog\":true,\"point_move\":true,\"device_open\":false,\"external_estop_status\":\"not_exposed\",\"standalone_start\":true,\"io_source\":\"live_preop\",\"auto_fault_reset\":true,\"startup_sequence\":\"test.out_once_with_feedback\"}");
        return 0;
    }
    if(argc<2||std::strcmp(argv[1],"--operator-enable-servo")||geteuid()!=0){
        std::fputs("No hardware opened. Explicit supervised servo request required. --status is offline.\n",stderr);
        return -1;
    }
    int pos=2;
    const char *uid_arg=std::getenv("SUDO_UID");
    if(pos+1<argc&&!std::strcmp(argv[pos],"--operator-uid")){
        uid_arg=argv[pos+1];pos+=2;
    }
    unsigned long uid=0,reason=0;
    if(!positive(uid_arg,UINT32_MAX-1,uid)){
        std::fputs("No hardware opened. Missing valid operator identity.\n",stderr);return -1;
    }
    operator_uid=uint32_t(uid);
    if(pos+1<argc&&!std::strcmp(argv[pos],"--io-seed")){
        if(!read_expected(argv[pos+1])){
            std::fputs("Invalid or stale comparison file. No hardware opened.\n",stderr);return -1;
        }
        pos+=2;
    }
    if(pos+1<argc&&!std::strcmp(argv[pos],"--restore-lock")){
        if(!positive(argv[pos+1],14,reason))return -1;
        pos+=2;
    }
    if(pos!=argc)return -1;
    if(!no_controller()||!runtime_ready(reason)){
        std::fputs("Existing controller, unfinished session or runtime not private. No hardware opened.\n",stderr);
        return -1;
    }
    if(reason){
        speed_jog_restore_lock(int(reason));
        std::fprintf(stderr,"Restored software motion lock (reason %lu).\n",reason);
    }
    std::puts("Supervised start requested. Original reset/enable sequence runs once; aligned enabled CSP axes retain their state. No motion session starts automatically.");
    return 1;
}
