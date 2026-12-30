#include "speed_jog.hpp"
#include "entry_support.hpp"
#include "reset_service.hpp"
#include "gripper_service.hpp"
#include "power_service.hpp"
#include <atomic>
#include <unistd.h>

#include "general_6s.h"
//#include "axis.h"
#include "roscomm.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>
#include <time.h>
#include <sys/mman.h>
#include <malloc.h>
#include <sched.h> /* sched_setscheduler() */
#include <thread>
#include <Eigen/Dense>
#include <deque> 
#include <iostream>
#include <sstream>
#include <fstream>  //ifstream

/****************************************************************************/

#include "ecrt.h"

/****************************************************************************/
using namespace Eigen;
extern General_6S* g_general_6s;
//extern Axis* axis;
// Application parameters
#define FREQUENCY 1000
#define CLOCK_TO_USE CLOCK_MONOTONIC
//#define MEASURE_TIMING

#define TARGET_POSITION         0 /*target position*/
#define CYCLIC_POSITION            8   /*Operation mode for 0x6060:0*/

/****************************************************************************/

#define NSEC_PER_SEC (1000000000L)
#define PERIOD_NS (NSEC_PER_SEC / FREQUENCY)    /*本次设置周期PERIOD_NS为1ms*/

#define DIFF_NS(A, B) (((B).tv_sec - (A).tv_sec) * NSEC_PER_SEC + \
        (B).tv_nsec - (A).tv_nsec)

#define TIMESPEC2NS(T) ((uint64_t) (T).tv_sec * NSEC_PER_SEC + (T).tv_nsec)

/****************************************************************************/

// EtherCAT
static ec_master_t* master = NULL;
static ec_master_state_t master_state = {};

static ec_domain_t* domain1 = NULL;
static ec_domain_state_t domain1_state = {};

static ec_slave_config_t* sc[8] = {};
static ec_slave_config_state_t sc_state[8] = {};

int flag[8] = { 0 };
int step_ms = 0;
/****************************************************************************/

// process data
static uint8_t* domain1_pd = NULL;

#define PANASONIC_5        0,6                        /*EtherCAT address on the bus*/
#define PANASONIC_4        0,5                        /*EtherCAT address on the bus*/
#define PANASONIC_3        0,4                        /*EtherCAT address on the bus*/
#define PANASONIC_2        0,3                        /*EtherCAT address on the bus*/
#define PANASONIC_1        0,2                        /*EtherCAT address on the bus*/
#define PANASONIC_0        0,1                        /*EtherCAT address on the bus*/
#define num_ 8

#define HITBOT_0        0,7 
#define MSC_Unit        0,0
uint16_t a[8] = { 0 };
uint16_t p[8] = {0, 1, 2, 3, 4, 5, 6, 7};
#define VID_PID 0x0000060a,0xed310001   /*Vendor ID, product code*/

#define VID_PID2 0x0000060a,0x00000002

#define VID_PID3 0x0000060a,0x00000001

//
std::atomic<bool> PowerStatus{false};
std::atomic<bool> NeedPowerOn{false};
std::atomic<bool> NeedPowerOff{false};
extern bool flag_jiazhua;
extern bool flag_xipan;
extern uint8_t part;
extern uint8_t part1;

std::deque<double> angle_deque;

std::deque<double> angle_deque_out;
std::deque<int> tor_deque_out;
bool count_start = 0;

using namespace std;

std::deque<double> trajectory;       // 队列存储整个路径中对应六个关节角度的插值

/*Offsets for PDO entries*/
static struct {
    unsigned int ctrl_word[6];
    unsigned int operation_mode[6];
    unsigned int target_position[6];
    //unsigned int touch_probe_function[6];
    unsigned int error_code[6];
    unsigned int status_word[6];
    unsigned int modes_of_operation_display[6];
    unsigned int position_actual_value[6];
    //unsigned int touch_probe_status[6];
    //unsigned int touch_probe_pos1_pos_value[6];
    unsigned int following_error_actual_value[6];
    //unsigned int digital_inputs[6];
    unsigned int digital[6];
    unsigned int target_velocity[6];
    unsigned int target_torque[6];
    unsigned int dummy_byte1[6];
    unsigned int position_offset[6];
    unsigned int velocity_offset[6];
    unsigned int torque_offset[6];
    unsigned int velocity_actual_value[6];
    unsigned int torque_actual_value[6];
    unsigned int dummy_byte2[6];
    unsigned int modes_of_operation[6];
    //unsigned int BC[6];
    unsigned int F[6];
}offset;
//jiazhua
static struct {
    unsigned int write_output1;  //写入数字输出状态
    unsigned int led_mode;  // LED状态
    unsigned int transfer_serial_index;  // RS485串行输入序号
    unsigned int transfer_serial_data;  // RS485串行输入数据
    unsigned int read_io_input;   // 读取数字输入状态
    unsigned int switch_input;
    unsigned int receiver_status;   // RS485数据接收状态
    unsigned int received_data_length;   // RS485已接收数据长度
    unsigned int receiver_serial_index;   // RS485串行输出序号
    unsigned int receiver_serial_data;   // RS485串行输出数据
    unsigned int transfer_enable;   // RS485控制字
} gripper_offset;
//MSC
static struct {
    unsigned int write_output_1_8;  //写入数字输出状态
    unsigned int write_output_9_16;  
    unsigned int A_output1;  //
    unsigned int A_output2;  //
    unsigned int A_output3;   //
    unsigned int A_output4;
    unsigned int read_input_1_8;   //
    unsigned int read_input_9_16;   //
    unsigned int A_input1;   // 
    unsigned int A_input2;   //
    unsigned int A_input3;   //
    unsigned int A_input4;   //
} msc_offset;

const static ec_pdo_entry_reg_t domain1_regs[] = {
    {PANASONIC_0, VID_PID, 0x6040, 0, &offset.ctrl_word[0]},
    {PANASONIC_0, VID_PID, 0x607A, 0, &offset.target_position[0]},
    {PANASONIC_0, VID_PID, 0x6060, 0, &offset.operation_mode[0] },
    {PANASONIC_0, VID_PID, 0x6041, 0, &offset.status_word[0]},
    {PANASONIC_0, VID_PID, 0x6064, 0, &offset.position_actual_value[0]},
    {PANASONIC_0, VID_PID, 0x6061, 0, &offset.modes_of_operation[0]},
    //
    {PANASONIC_1, VID_PID, 0x6040, 0, &offset.ctrl_word[1]},
    {PANASONIC_1, VID_PID, 0x607A, 0, &offset.target_position[1]},
    {PANASONIC_1, VID_PID, 0x6060, 0, &offset.operation_mode[1] },
    {PANASONIC_1, VID_PID, 0x6041, 0, &offset.status_word[1]},
    {PANASONIC_1, VID_PID, 0x6064, 0, &offset.position_actual_value[1]},
    {PANASONIC_1, VID_PID, 0x6061, 0, &offset.modes_of_operation[1]},
    //
    {PANASONIC_2, VID_PID, 0x6040, 0, &offset.ctrl_word[2]},
    {PANASONIC_2, VID_PID, 0x607A, 0, &offset.target_position[2]},
    {PANASONIC_2, VID_PID, 0x6060, 0, &offset.operation_mode[2] },
    {PANASONIC_2, VID_PID, 0x6041, 0, &offset.status_word[2]},
    {PANASONIC_2, VID_PID, 0x6064, 0, &offset.position_actual_value[2]},
    {PANASONIC_2, VID_PID, 0x6061, 0, &offset.modes_of_operation[2]},
    //
    {PANASONIC_3, VID_PID, 0x6040, 0, &offset.ctrl_word[3]},
    {PANASONIC_3, VID_PID, 0x607A, 0, &offset.target_position[3]},
    {PANASONIC_3, VID_PID, 0x6060, 0, &offset.operation_mode[3] },
    {PANASONIC_3, VID_PID, 0x6041, 0, &offset.status_word[3]},
    {PANASONIC_3, VID_PID, 0x6064, 0, &offset.position_actual_value[3]},
    {PANASONIC_3, VID_PID, 0x6061, 0, &offset.modes_of_operation[3]},
       
    {PANASONIC_4, VID_PID, 0x6040, 0, &offset.ctrl_word[4]},
    {PANASONIC_4, VID_PID, 0x607A, 0, &offset.target_position[4]},
    {PANASONIC_4, VID_PID, 0x6060, 0, &offset.operation_mode[4] },
    {PANASONIC_4, VID_PID, 0x6041, 0, &offset.status_word[4]},
    {PANASONIC_4, VID_PID, 0x6064, 0, &offset.position_actual_value[4]},
    {PANASONIC_4, VID_PID, 0x6061, 0, &offset.modes_of_operation[4]},
  
    {PANASONIC_5, VID_PID, 0x6040, 0, &offset.ctrl_word[5]},
    {PANASONIC_5, VID_PID, 0x607A, 0, &offset.target_position[5]},
    {PANASONIC_5, VID_PID, 0x6060, 0, &offset.operation_mode[5] },
    {PANASONIC_5, VID_PID, 0x6041, 0, &offset.status_word[5]},
    {PANASONIC_5, VID_PID, 0x6064, 0, &offset.position_actual_value[5]},
    {PANASONIC_5, VID_PID, 0x6061, 0, &offset.modes_of_operation[5]},

    //jiahzua
    {HITBOT_0, VID_PID2, 0x6200, 0x01, &gripper_offset.write_output1},  //写入数字输出状态
    {HITBOT_0, VID_PID2, 0x2a00, 0x00, &gripper_offset.led_mode},  //LED状态
    {HITBOT_0, VID_PID2, 0x2022, 0x01, &gripper_offset.transfer_enable},  //RS485控制字
    {HITBOT_0, VID_PID2, 0x2022, 0x06, &gripper_offset.transfer_serial_index},  //RS485串行输入序号
    {HITBOT_0, VID_PID2, 0x2022, 0x07, &gripper_offset.transfer_serial_data},  //RS485串行输入数据
    {HITBOT_0, VID_PID2, 0x6000, 0x01, &gripper_offset.read_io_input},   //读取数字输入状态
    {HITBOT_0, VID_PID2, 0x6000, 0x02, &gripper_offset.switch_input},   //
    {HITBOT_0, VID_PID2, 0x2022, 0x02, &gripper_offset.receiver_status},   //RS485数据接收状态
    {HITBOT_0, VID_PID2, 0x2022, 0x03, &gripper_offset.received_data_length},   //RS485已接收数据长度
    {HITBOT_0, VID_PID2, 0x2022, 0x04, &gripper_offset.receiver_serial_index},   //RS485串行输出序号
    {HITBOT_0, VID_PID2, 0x2022, 0x05, &gripper_offset.receiver_serial_data},   //RS485串行输出数据

    //msc
    {MSC_Unit, VID_PID3, 0x6200, 0x01, &msc_offset.write_output_1_8}, 
    {MSC_Unit, VID_PID3, 0x6200, 0x02, &msc_offset.write_output_9_16}, 
    {MSC_Unit, VID_PID3, 0x6411, 0x01, &msc_offset.A_output1}, 
    {MSC_Unit, VID_PID3, 0x6411, 0x02, &msc_offset.A_output2}, 
    {MSC_Unit, VID_PID3, 0x6411, 0x03, &msc_offset.A_output3}, 
    {MSC_Unit, VID_PID3, 0x6411, 0x04, &msc_offset.A_output4}, 
    {MSC_Unit, VID_PID3, 0x6000, 0x01, &msc_offset.read_input_1_8}, 
    {MSC_Unit, VID_PID3, 0x6000, 0x02, &msc_offset.read_input_9_16}, 
    {MSC_Unit, VID_PID3, 0x6401, 0x01, &msc_offset.A_input1}, 
    {MSC_Unit, VID_PID3, 0x6401, 0x02, &msc_offset.A_input2}, 
    {MSC_Unit, VID_PID3, 0x6401, 0x03, &msc_offset.A_input3}, 
    {MSC_Unit, VID_PID3, 0x6401, 0x04, &msc_offset.A_input4}, 

    {}

};

/***************************************************************************/
/*Config PDOs*/
static ec_pdo_entry_info_t device_pdo_entries[] = {
    {0x6040, 0x00, 16},
    {0x607a, 0x00, 32},
    {0x6060, 0x00, 8},
    {0x6041, 0x00, 16},
    {0x6064, 0x00, 32},
    //{0x603f, 0x00, 16},
    //{0x6077, 0x00, 16},
    {0x6061, 0x00, 8},


};

static ec_pdo_info_t device_pdos[] = {
    //RxPdo
    {0x1600, 3, device_pdo_entries + 0 },
    //TxPdo
    {0x1A00, 3, device_pdo_entries + 3 }

};

static ec_sync_info_t device_syncs[] = {
    { 0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE },
    { 1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE },
    { 2, EC_DIR_OUTPUT, 1, device_pdos + 0, EC_WD_ENABLE },
    { 3, EC_DIR_INPUT, 1, device_pdos + 1, EC_WD_DISABLE },
    { 0xFF}
};

//jiazhua
ec_pdo_entry_info_t device2_pdo_entries[] = {
    {0x6200, 0x01, 8},
    {0x2a00, 0x00, 8},
    {0x2022, 0x01, 8},
    {0x2022, 0x06, 8},
    {0x2022, 0x07, 32},
    {0x6000, 0x01, 8},
    {0x6000, 0x02, 8},
    {0x2022, 0x02, 8},
    {0x2022, 0x03, 8},
    {0x2022, 0x04, 8},
    {0x2022, 0x05, 32},
};

ec_pdo_info_t device2_pdos[] = {
    {0x1600, 5, device2_pdo_entries + 0},
    {0x1a00, 6, device2_pdo_entries + 5},
};

ec_sync_info_t device2_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, device2_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, device2_pdos + 1, EC_WD_DISABLE},
    {0xff}
};


//MSC
ec_pdo_entry_info_t device3_pdo_entries[] = {
    {0x6200, 0x01, 8},
    {0x6200, 0x02, 8},
    {0x6411, 0x01, 16},
    {0x6411, 0x02, 16},
    {0x6411, 0x03, 16},
    {0x6411, 0x04, 16},
    {0x6000, 0x01, 8},
    {0x6000, 0x02, 8},
    {0x6401, 0x01, 16},
    {0x6401, 0x02, 16},
    {0x6401, 0x03, 16},
    {0x6401, 0x04, 16},
};

ec_pdo_info_t device3_pdos[] = {
    {0x1600, 6, device3_pdo_entries + 0},
    {0x1a00, 6, device3_pdo_entries + 6},
};

ec_sync_info_t device3_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, device3_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, device3_pdos + 1, EC_WD_DISABLE},
    {0xff}
};

static unsigned int counter = 0;
static unsigned int blink = 0;
static unsigned int sync_ref_counter = 0;
const struct timespec cycletime = { 0, PERIOD_NS };

/*****************************************************************************/

struct timespec timespec_add(struct timespec time1, struct timespec time2)
{
    struct timespec result;

    if ((time1.tv_nsec + time2.tv_nsec) >= NSEC_PER_SEC) {
        result.tv_sec = time1.tv_sec + time2.tv_sec + 1;
        result.tv_nsec = time1.tv_nsec + time2.tv_nsec - NSEC_PER_SEC;
    }
    else {
        result.tv_sec = time1.tv_sec + time2.tv_sec;
        result.tv_nsec = time1.tv_nsec + time2.tv_nsec;
    }

    return result;
}

//jiazhua
//发送Modbus指令到夹爪
// void send_modbus_command(uint8_t Index, uint32_t data) {
//     EC_WRITE_U8(domain1_pd + gripper_offset.transfer_serial_index, Index);
//     EC_WRITE_U32(domain1_pd + gripper_offset.transfer_serial_data, data);
// }

//设置数字输出状态
//控制柜io
void set_msc_digital_output(uint8_t out1_state) {
    EC_WRITE_U8(domain1_pd + msc_offset.write_output_1_8, out1_state);
}
//末端io
void set_gripper_digital_output(uint8_t out2_state) {
    EC_WRITE_U8(domain1_pd + gripper_offset.write_output1, out2_state);
}


//读取数字输入状态
uint8_t read_gripper_digital_input() {
    return EC_READ_U8(domain1_pd + msc_offset.read_input_1_8);
}


void print_current_pos(Encoder_Param encoder_param)
{
	double pos_cur_ang[6]; ///当前位置角度值,角度制
	double pos_cur_ang_inc[6]; ///当前位置角度值,角度制
	double pos_cur_ang_inc_zero_angle[6]; ///当前位置角度值,角度制
	double inc;
	for (int i = 0; i < 6; i++)
	{
		pos_cur_ang[i] = g_general_6s->getActPositionAngle(i); ///获取当前位置角度值
		pos_cur_ang_inc[i] = (pos_cur_ang[i] * encoder_param.direction[i] * encoder_param.reducRatio[i] + encoder_param.singleTurnEncoder[i] + encoder_param.deviation[i]) * (1 << encoder_param.encoderResolution[i]) / 360.0;
		// pos_cur_ang_inc[i] = angleToInc(pos_cur_ang[i],i,encoder_); ///获取当前位置角度值
		pos_cur_ang_inc_zero_angle[i] = pos_cur_ang_inc[i] * 360 / (1 << encoder_param.encoderResolution[i])- encoder_param.singleTurnEncoder[i];	
	}
	printf("current_pos %lf %lf %lf %lf %lf %lf \n", pos_cur_ang[0], pos_cur_ang[1], pos_cur_ang[2], pos_cur_ang[3], pos_cur_ang[4], pos_cur_ang[5]);
	printf("absolute_pos_inc %lf %lf %lf %lf %lf %lf \n", pos_cur_ang_inc[0], pos_cur_ang_inc[1], pos_cur_ang_inc[2], pos_cur_ang_inc[3], pos_cur_ang_inc[4], pos_cur_ang_inc[5]);
	printf("pos_offset_inc %lf %lf %lf %lf %lf %lf \n", pos_cur_ang_inc_zero_angle[0], pos_cur_ang_inc_zero_angle[1], pos_cur_ang_inc_zero_angle[2], pos_cur_ang_inc_zero_angle[3], pos_cur_ang_inc_zero_angle[4], pos_cur_ang_inc_zero_angle[5]);
}
/*****************************************************************************/

static bool domain_read_ok=false;
void check_domain1_state(void)
{
    ec_domain_state_t ds;

    domain_read_ok=ecrt_domain_state(domain1, &ds)==0;
    if(!domain_read_ok) ds={};

    domain1_state = ds;
}

/*****************************************************************************/

void check_master_state(void)
{
    ec_master_state_t ms;

    if(ecrt_master_state(master, &ms)!=0) ms={};

    master_state = ms;
}

/****************************************************************************/


void check_slave_config_states(ec_slave_config_t* sc, int i)
{

    ec_slave_config_state_t s;
    if(ecrt_slave_config_state(sc, &s)!=0) s={};
    //printf("slave[%d]: State 0x%02X.\n", i, s.al_state);
    //printf("slave[%d]: %s.\n", i, s.online ? "online" : "offline");
    //printf("slave[%d]: %soperational.\n", i, s.operational ? "" : "Not ");
    flag[i] = s.online && s.operational && s.al_state==8;
    sc_state[i] = s;
}

/****************************************************************************/

void cyclic_task(const startup::Snapshot &initial)
{
    startup::Sequence startup_seq(initial);
    auto apply_startup=[&](startup::Step step,const int32_t *q){
        if(!step.write)return;
        for(int j=0;j<6;++j){
            if(step.track)EC_WRITE_S32(domain1_pd+offset.target_position[j],q[j]);
            EC_WRITE_U16(domain1_pd+offset.ctrl_word[j],step.words[j]);
        }
    };
    static uint16_t command = 0x004F;//用来帮助判断状态字的值
    uint16_t    status; //读取伺服状态

    struct timespec wakeupTime, time;
    #ifdef MEASURE_TIMING
        struct timespec startTime, endTime, lastStartTime = {};
        uint32_t period_ns = 0, exec_ns = 0, latency_ns = 0,
            latency_min_ns = 0, latency_max_ns = 0,
            period_min_ns = 0, period_max_ns = 0,
            exec_min_ns = 0, exec_max_ns = 0;
    #endif

    // get current time
    clock_gettime(CLOCK_TO_USE, &wakeupTime);

    while (1) {
        wakeupTime = timespec_add(wakeupTime, cycletime);
        clock_nanosleep(CLOCK_TO_USE, TIMER_ABSTIME, &wakeupTime, NULL);
        // Never replay missed millisecond frames in a fast catch-up burst.
        struct timespec actual_wakeup;
        clock_gettime(CLOCK_TO_USE, &actual_wakeup);
        if (DIFF_NS(wakeupTime, actual_wakeup) > PERIOD_NS)
            wakeupTime = actual_wakeup;

        // Write application time to master
        //
        // It is a good idea to use the target time (not the measured time) as
        // application time, because it is more stable.
        //
        const bool time_ok=ecrt_master_application_time(master, TIMESPEC2NS(wakeupTime))==0;

        #ifdef MEASURE_TIMING
            clock_gettime(CLOCK_TO_USE, &startTime);
            latency_ns = DIFF_NS(wakeupTime, startTime);
            period_ns = DIFF_NS(lastStartTime, startTime);
            exec_ns = DIFF_NS(lastStartTime, endTime);
            lastStartTime = startTime;

            if (latency_ns > latency_max_ns) {
                latency_max_ns = latency_ns;
            }
            if (latency_ns < latency_min_ns) {
                latency_min_ns = latency_ns;
            }
            if (period_ns > period_max_ns) {
                period_max_ns = period_ns;
            }
            if (period_ns < period_min_ns) {
                period_min_ns = period_ns;
            }
            if (exec_ns > exec_max_ns) {
                exec_max_ns = exec_ns;
            }
            if (exec_ns < exec_min_ns) {
                exec_min_ns = exec_ns;
            }
        #endif

        // receive process data
        bool received = ecrt_master_receive(master)==0 && ecrt_domain_process(domain1)==0;
        const uint64_t sampled_us = axis_clock_us();

        // check process data state (optional)
        check_domain1_state();
        // ec_generic may still have the outstanding frame in the NIC RX path.
        // Poll only that same datagram once, before reading ANY input PDO.
        // No queue/send here. Preserve the original sample clock for deadlines.
        const uint64_t wake_us=TIMESPEC2NS(wakeupTime)/1000;
        if(received&&time_ok&&domain_read_ok&&domain1_state.wc_state==EC_WC_ZERO&&
           domain1_state.working_counter==0&&startup_seq.confirmed()&&!startup_seq.holding_idle()&&
           !speed_power_active()&&sampled_us>=wake_us&&sampled_us-wake_us<=200){
            const auto until=sampled_us+60;
            const timespec rx_deadline{time_t(until/1000000),long(until%1000000)*1000};
            received=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&rx_deadline,nullptr)==0;
            const auto rx_start=axis_clock_us();
            received=received&&rx_start>=until&&rx_start-sampled_us<=150&&
                ecrt_master_receive(master)==0&&ecrt_domain_process(domain1)==0;
            if(received){
                check_domain1_state();
                const auto rx_end=axis_clock_us();
                received=domain_read_ok&&rx_end>=rx_start&&rx_end-sampled_us<=180;
                if(received&&domain1_state.wc_state==EC_WC_COMPLETE&&domain1_state.working_counter==24)
                    speed_late_frame();
            }
        }
        signed int actualInc[6];
        // 依次将六个位置实际值写入过程数据domain1_pd中
        for (unsigned int i = 0; i < 6; i++)
        {
            actualInc[i] = EC_READ_S32(domain1_pd + offset.position_actual_value[i]);   
            //g_general_6s->get_actual_position(actualInc[i],i);

        }
        signed int actualtor[6];
            
        //printf("Tor %d",actualtor[2]);
        //std::deque<double> angle_deque_out;
        //std::deque<double> tor_deque_out;
        // if(PowerStatus && count_start ){
        //         for(int i = 0; i<6;i++){
        //             actualtor[i] = EC_READ_S16(domain1_pd + offset.torque_actual_value[i]); 
        //             tor_deque_out.push_back(actualtor[i]);
        //             angle_deque_out.push_back(g_general_6s->getActPositionAngle(i));
        //         }
        //     }
            
        g_general_6s->set_act_inc(actualInc);   // 写入真实编码值

        if (counter) {
            counter--;
        }
        else { // do this at 1 Hz
            counter = FREQUENCY*2;

            // check for master state (optional)
            check_master_state();
            // check for slave configuration state(s)
            for (int i = 0; i < 8; i++)//检查从站
            {
                check_slave_config_states(sc[i], i);


            }

            #ifdef MEASURE_TIMING
                period_max_ns = 0;
                period_min_ns = 0xffffffff;
                exec_max_ns = 0;
                exec_min_ns = 0xffffffff;
                latency_max_ns = 0;
                latency_min_ns = 0xffffffff;
            #endif

            // calculate new process data
            blink = !blink;
        }
        /*Read state*/
        /*
        step_ms++; 
        if(step_ms>1000)
        {
            for(int i=0;i<6;i++)
            {
                status = EC_READ_U16(domain1_pd + offset.status_word[i]);//读取状态字
                cout<<"status_vord["<<i<<"]=" << status<<endl;
            }
            cout<<"------------"<<endl;
            for(int i=0;i<6;i++)
            {
                status = EC_READ_U16(domain1_pd + offset.ctrl_word[i]);//读取状态字
                cout<<"ctrl_word["<<i<<"]=" << status<<endl;
            }
            cout<<"------------"<<endl;
            for(int i=0;i<6;i++)
            {
                status = EC_READ_S8(domain1_pd + offset.operation_mode[i]);//读取状态字
                cout<<"operation_mode["<<i<<"]=" << status<<endl;
            }
            cout<<"------------"<<endl;
            step_ms=0;
        }
        */

        /*主程序*/

        // One output owner; explicit jog and gripper requests share this cycle.
        // Legacy trajectory/IO network receivers remain disabled.
        uint16_t drive_states[6];
        int8_t modes[6],displays[6];
        int32_t previous[6],teaching_targets[6];
        ec_master_state_t live_master{};
        uint32_t complete_flags=0;
        if(!time_ok)complete_flags|=1;
        if(!received)complete_flags|=2;
        if(!(domain1_state.wc_state==EC_WC_COMPLETE && domain1_state.working_counter==24))complete_flags|=4;
        if(!(ecrt_master_state(master,&live_master)==0 && live_master.link_up && live_master.slaves_responding==8 && live_master.al_states==8))complete_flags|=8;
        for(int j=0;j<6;++j){
            drive_states[j]=EC_READ_U16(domain1_pd+offset.status_word[j]);
            previous[j]=EC_READ_S32(domain1_pd+offset.target_position[j]);
            modes[j]=EC_READ_S8(domain1_pd+offset.operation_mode[j]);
            displays[j]=EC_READ_S8(domain1_pd+offset.modes_of_operation[j]);
        }
        for(int n=0;n<8;++n){
            ec_slave_config_state_t slave{};
            const bool slave_ok=ecrt_slave_config_state(sc[n],&slave)==0 && slave.online && slave.operational && slave.al_state==8;
            if(!slave_ok)complete_flags|=16;
        }
        const bool complete=complete_flags==0;
        if(speed_power_active())NeedPowerOn=false;
        if(startup_seq.confirmed()&&!speed_power_active()){
            const bool held=startup_seq.holding_idle();
            bool idle_verified=false;
            if(held||complete_flags==4){
                idle_verified=teach_parameters_ready.load(std::memory_order_acquire);
                for(int j=0;j<6;++j)idle_verified=idle_verified&&modes[j]==8;
                if(held)idle_verified=idle_verified&&complete&&speed_jog_idle_unchanged(actualInc,previous);
                else idle_verified=idle_verified&&domain_read_ok&&domain1_state.working_counter<24&&
                    speed_jog_idle_before_gap(sampled_us);
            }
            startup_seq.observe_running(sampled_us,axis_clock_us(),complete,drive_states,displays,complete_flags,idle_verified);
            if(!held&&startup_seq.holding_idle()){
                speed_jog_drop_idle_session();
                speed_idle_gap(sampled_us,domain1_state.working_counter);
            }
            if(!startup_seq.confirmed()){
                PowerStatus=false;speed_jog_stop_request();
                speed_startup_feedback(startup_seq.feedback_diagnostic());
                speed_startup_progress(startup_seq.phase(),startup_seq.issue());
            }
        }
        if(NeedPowerOn.load(std::memory_order_relaxed)){
            const auto step=startup_seq.tick(sampled_us,axis_clock_us(),complete,
                                             actualInc,previous,drive_states,displays);
            const auto commit_us=axis_clock_us();
            if(step.write && (commit_us<sampled_us||commit_us-sampled_us>3000))
                startup_seq.failed_send();
            else apply_startup(step,actualInc);
            if(startup_seq.confirmed()){
                PowerStatus=true;NeedPowerOn=false;
            }else if(startup_seq.phase()==startup::Phase::Blocked){
                NeedPowerOn=false;speed_jog_stop_request();
            }
            speed_startup_progress(startup_seq.phase(),startup_seq.issue());
        }
        // Once a start fails, revoke a pending request on drives confirmed
        // non-enabled. Do not drop torque from a possibly supporting axis.
        const auto cancel_us=axis_clock_us();
        const bool feedback_fresh=cancel_us>=sampled_us && cancel_us-sampled_us<=3000;
        if(startup_seq.phase()==startup::Phase::Blocked && complete && feedback_fresh && !speed_power_active()){
            for(int j=0;j<6;++j){
                const auto sw=drive_states[j];
                if(startup::disabled(sw)||(sw&0x6f)==0x21||(sw&0x6f)==0x23||(sw&0x4f)==8)
                    EC_WRITE_U16(domain1_pd+offset.ctrl_word[j],0);
                else if((sw&0x6f)==7)
                    EC_WRITE_U16(domain1_pd+offset.ctrl_word[j],0x0002);
            }
        }
        struct RuntimeRecoveryContext {startup::Sequence *sequence;uint64_t sample;};
        RuntimeRecoveryContext recovery_context{&startup_seq,sampled_us};
        const SpeedJogRuntimeRecovery recovery{&recovery_context,
            [](void *value){
                auto &context=*static_cast<RuntimeRecoveryContext*>(value);
                return context.sequence->recovery_sample_valid(context.sample)&&!speed_power_active()&&
                    teach_parameters_ready.load(std::memory_order_acquire);
            },
            [](void *value,uint64_t sample){
                auto &sequence=*static_cast<RuntimeRecoveryContext*>(value)->sequence;
                // RT verified this exact sample and won the explicit RESET.
                // This is software readiness only: never a PDO/enable command.
                sequence.confirm_runtime_recovery(sample);
                PowerStatus=true;NeedPowerOn=false;
                speed_startup_progress(sequence.phase(),sequence.issue());
            }};
        if(speed_jog_tick(actualInc,previous,drive_states,modes,displays,complete,
                          startup_seq.confirmed() && !speed_power_active() && teach_parameters_ready.load(std::memory_order_acquire)
                          && !startup_seq.holding_idle(),sampled_us,teaching_targets,&recovery)){
            const uint64_t before_write=axis_clock_us();
            if(before_write>=sampled_us && before_write-sampled_us<=3000){
                for(int j=0;j<6;++j)EC_WRITE_S32(domain1_pd+offset.target_position[j],teaching_targets[j]);
            }else speed_jog_stop_request();
        }

        // Only bit 0 of the original terminal output is controlled here.
        // begin validates this cycle's readiness/idle state and request expiry.
        uint8_t gripper_next=0;
        uint64_t gripper_request=0;
        const bool gripper_write=speed_gripper_begin(
            EC_READ_U8(domain1_pd+gripper_offset.write_output1),sampled_us,
            &gripper_next,&gripper_request);
        if(gripper_write)EC_WRITE_U8(domain1_pd+gripper_offset.write_output1,gripper_next);

        SpeedJogStatus power_feedback{};
        const bool power_status=speed_jog_read_status(&power_feedback);
        const auto power_step=speed_power_tick(sampled_us,axis_clock_us(),complete&&power_status,
            !power_status||power_feedback.session,actualInc,previous,drive_states);
        if(power_step.write){
            const auto commit_us=axis_clock_us();
            if(commit_us<sampled_us||commit_us-sampled_us>3000)speed_power_failed_send();
            else for(int j=0;j<6;++j)
                EC_WRITE_U16(domain1_pd+offset.ctrl_word[j],power_step.word);
        }

        /*主程序*/
        // if (IO_ISCHANGE)
        // {
        //     printf("IO_ISCHANGE%d io_data%d\n", IO_ISCHANGE, io_data);
        //     //EC_WRITE_S32(domain1_pd + offset.io_out, io_data);
        //     IO_ISCHANGE = 0;
        // }

        if (sync_ref_counter) {
            sync_ref_counter--;
        }
        else {
            sync_ref_counter = 1; // sync every cycle

            clock_gettime(CLOCK_TO_USE, &time);
            //ecrt_master_sync_reference_clock_to(master, TIMESPEC2NS(time));
            ecrt_master_sync_reference_clock(master);
        }
        ecrt_master_sync_slave_clocks(master);

        // send process data
        const bool sent=ecrt_domain_queue(domain1)==0 && ecrt_master_send(master)==0;
        if(gripper_write)speed_gripper_finish(gripper_request,sent);
        if(!sent){
            speed_power_failed_send();
            apply_startup(startup_seq.failed_send(),actualInc);
            speed_startup_progress(startup_seq.phase(),startup_seq.issue());
            NeedPowerOn=false;PowerStatus=false;
            speed_jog_stop_request();
        }
        if(sent&&speed_power_exit_ready(axis_clock_us())){
            PowerStatus=false;NeedPowerOn=false;
            return;
        }

        #ifdef MEASURE_TIMING
            clock_gettime(CLOCK_TO_USE, &endTime);
        #endif
    }
}

/****************************************************************************/

void joint_move_test()
{
    VectorXd target_point_joint_test(6); ///目标位置,角度制
    VectorXd origin_point_joint_test(6); ///初始位置,角度制
    VectorXd vel_current_joint_test(6);	 ///当前速度,角度制
    VectorXd acc_current_joint_test(6);	 ///当前加速度,角度制
    double pos_cur_ang[6]={0};				 ///
    for (int i = 0; i < 6; i++)
    {
        pos_cur_ang[i] = g_general_6s->getActPositionAngle(i); ///获取当前位置角度值
    }
    for (int i = 0; i < 6; i++)
    {
        origin_point_joint_test(i) = pos_cur_ang[i]; ///当前位置作为起始位置
    }
    
   
    target_point_joint_test(0) = pos_cur_ang[0] + -10;
    target_point_joint_test(1) = pos_cur_ang[1] + -10;
    target_point_joint_test(2) = pos_cur_ang[2] + -10;
    target_point_joint_test(3) = pos_cur_ang[3] + -10;
    target_point_joint_test(4) = pos_cur_ang[4] + 10;
    target_point_joint_test(5) = pos_cur_ang[5] + 10; 
    ///从当前位置开始运动固定角度
     
   
    /*
    target_point_joint_test(0) = 0;
    target_point_joint_test(1) = 0;
    target_point_joint_test(2) = 0;
    target_point_joint_test(3) = 0;
    target_point_joint_test(4) = 0;
    target_point_joint_test(5) = 0; ///从当前位置开始运动固定角度
    */
   
    vel_current_joint_test << 0, 0, 0, 0, 0, 0;		  ///设置当前速度
    acc_current_joint_test << 0, 0, 0, 0, 0, 0;		  ///设置当前加速度
    double Ts_joint_test = 0.001;					  ///设置运动周期
    double velPerc_joint_test = 10;					  ///设置速度百分比
    double accPerc_joint_test = 10;					  ///设置加速度百分比
    double decPerc_joint_test = 10;					  ///设置减速度百分比
    double jerkPerc_joint_test = 10;					  ///设置雅可比速度百分比
    std::deque<double> trajectory_joint_test;
    ///计算关节插补
    g_general_6s->move_joint_interp(target_point_joint_test,
        origin_point_joint_test, vel_current_joint_test, acc_current_joint_test, Ts_joint_test, velPerc_joint_test,
        accPerc_joint_test, decPerc_joint_test, jerkPerc_joint_test, trajectory_joint_test);

    if (!PowerStatus) ///判断使能状态
        NeedPowerOn=1;			  ///开启使能

    g_general_6s->set_angle_deque(trajectory_joint_test); ///设置运动轨迹
	
    sleep(5);
    
    double cur_angle_double[6];
    while (PowerStatus ) ///&& !g_general_6s->get_angle_deque().empty()
    {
        for (int i = 0; i < 6; i++)
        {
            cur_angle_double[i] = g_general_6s->getActPositionAngle(i); ///
            //cur_angle_tor[i] = g_general_6s->get_actual_torque(i); ///
            //cur_angle_double[i] = g_general_6s->get_actual_position(actualInc[i],i);
        }
        printf("joint_move_test %lf %lf %lf %lf %lf %lf \n", cur_angle_double[0], cur_angle_double[1], cur_angle_double[2], cur_angle_double[3], cur_angle_double[4], cur_angle_double[5]);
        //printf("tor %lf %lf %lf %lf %lf %lf \n", cur_angle_tor[0], cur_angle_tor[1], cur_angle_tor[2], cur_angle_tor[3], cur_angle_tor[4], cur_angle_tor[5]);
		if (g_general_6s->get_angle_deque().empty() && PowerStatus) ///判断运动状态
			NeedPowerOff=1;	
        sleep(1);
        
    }
        
    // 存储数据
	//double cur_angle_double[6];
	// double cur_angle_vel[6];
	double cur_angle_tor[6];
	//打开文件
	// 打开文件
	FILE *outFile0 = fopen("/home/inexbot/data/data_i1.txt", "w");

	FILE *outFile1 = fopen("/home/inexbot/data/data_o1.txt", "w");
	// FILE *outFile2 = fopen("/home/inexbot/robot/data_o2.txt", "w");
	FILE *outFile3 = fopen("/home/inexbot/data/data_o3.txt", "w");
	int len = trajectory_joint_test.size(),len1 = angle_deque_out.size();
	
	cout << "traj_output_len: " << len1 << endl;
	cout << " input_len - output_len : " << len1 - len << endl;

	int k = 0;
	while(k<len)  ///循环检测使能状态
	{
		for(int i=0;i<6;i++)
		{
			cur_angle_double[i] = trajectory_joint_test[k+i];  /// 获取当前位置角度值
			// cur_angle_vel[i] = g_general_6s->get_actual_velocity(i);  /// 获取当前速度的值
			// cur_angle_tor[i] = trajectory_joint_torque_out[k+i]; /// 获取当前位置力矩
		}
		k = k+6;
		
		//写入数据
		fprintf(outFile0,"joint_move_test_angle %lf %lf %lf %lf %lf %lf \n",cur_angle_double[0],cur_angle_double[1],cur_angle_double[2],cur_angle_double[3],cur_angle_double[4],cur_angle_double[5]);
	}
	fclose(outFile0);

	k = 0;
	while(k<len1)  ///循环检测使能状态
	{
		for(int i=0;i<6;i++)
		{
			cur_angle_double[i] = angle_deque_out[k+i];  /// 获取当前位置角度值
			// cur_angle_vel[i] = g_general_6s->get_actual_velocity(i);  /// 获取当前速度的值
			cur_angle_tor[i] = tor_deque_out[k+i]; /// 获取当前位置力矩
		}
		k = k+6;
		
		//写入数据
		fprintf(outFile1,"joint_move_test_angle %lf %lf %lf %lf %lf %lf \n",cur_angle_double[0],cur_angle_double[1],cur_angle_double[2],cur_angle_double[3],cur_angle_double[4],cur_angle_double[5]);
		// fprintf(outFile2,"joint_move_test_vel %lf %lf %lf %lf %lf %lf \n",cur_angle_vel[0],cur_angle_vel[1],cur_angle_vel[2],cur_angle_vel[3],cur_angle_vel[4],cur_angle_vel[5]);
		fprintf(outFile3,"joint_move_test_tor %lf %lf %lf %lf %lf %lf \n",cur_angle_tor[0],cur_angle_tor[1],cur_angle_tor[2],cur_angle_tor[3],cur_angle_tor[4],cur_angle_tor[5]);

	}
	//关闭文件
	fclose(outFile1);
	// fclose(outFile2);
	fclose(outFile3);
	cout << "数据存储完成!" << endl; 
}

void check_angle_queue_empty()
{
    double current_angle_double[6];
    //double cur_angle_tor[6];
    while (PowerStatus)
    {
        // for (int i = 0; i < 6; i++)
        // {
        //     current_angle_double[i] = g_general_6s->getActualPositionAngle(i); // 目前的关节角度
        //     //cur_angle_tor[i] = g_general_6s->get_actual_torque(i); //
        //     //current_angle_double[i] = g_general_6s->get_actual_position(actualPulse[i],i);
        // }
        // printf("move_home_position %lf %lf %lf %lf %lf %lf \n", current_angle_double[0], current_angle_double[1], current_angle_double[2], current_angle_double[3], current_angle_double[4], current_angle_double[5]);
        //printf("tor %lf %lf %lf %lf %lf %lf \n", cur_angle_tor[0], cur_angle_tor[1], cur_angle_tor[2], cur_angle_tor[3], cur_angle_tor[4], cur_angle_tor[5]);
        if (g_general_6s->get_angle_deque().empty() && PowerStatus) // 判断运动状态
        {
            NeedPowerOff = 1;
            return ;
        }
        sleep(1);
    }
}

void get_joint_Position_initial(VectorXd &position_current_angle)
{
     for (int i = 0; i < 6; i++)
    {
        position_current_angle[i] = g_general_6s->getActPositionAngle(i); // 获取当前位置角度值
    }
}

void move_home_position(VectorXd origin_point_joint_test = VectorXd::Zero(6))   
{
    VectorXd target_point_joint_test(6);         // 目标位置,角度制
    VectorXd velocity_current_joint_test(6);	 // 当前速度,角度制
    VectorXd acceleration_current_joint_test(6); // 当前加速度,角度制

    // 设置目标位置角度值，从当前位置开始运动固定角度
    target_point_joint_test(0) = 0;
    target_point_joint_test(1) = 0;
    target_point_joint_test(2) = 0;
    target_point_joint_test(3) = 0;
    target_point_joint_test(4) = 0;
    target_point_joint_test(5) = 0;
    velocity_current_joint_test << 0, 0, 0, 0, 0, 0;		  // 设置当前速度
    acceleration_current_joint_test << 0, 0, 0, 0, 0, 0;      // 设置当前加速度
    double Ts_joint_test = 0.001;					          // 设置运动周期
    double velocityPercent_joint_test = 50;					  // 设置速度百分比
    double accelerationPercent_joint_test = 10;				  // 设置加速度百分比
    double decelerationPercent_joint_test = 10;				  // 设置减速度百分比
    double jacobiPercent_joint_test = 10;					  // 设置雅可比速度百分比 ，这些参数对应的是什么

    //************************************ 计算关节角度插补 ********************************
    std::deque<double> trajectory_joint_test;       // 队列存储整个路径中对应六个关节角度的插值

    // 计算完整个运动过程的的六关节角度序列，存入trajectory_joint_test队列中
    g_general_6s->move_joint_interp(target_point_joint_test,
        origin_point_joint_test, velocity_current_joint_test, acceleration_current_joint_test, Ts_joint_test, velocityPercent_joint_test,
        accelerationPercent_joint_test, decelerationPercent_joint_test, jacobiPercent_joint_test, trajectory_joint_test);

    if (!PowerStatus) // 判断使能状态
        NeedPowerOn = true;		  // 开启使能


    // 插补轨迹写入运动队列
    g_general_6s->add_angle_deque(trajectory_joint_test); // 设置运动轨迹，整个轨迹的关节角度序列

    //sleep(5);
}


/// \brief 设置起始位置和目标位置的关节角度，利用关节插补计算轨迹，然后写入关节角度序列
/// \return 空
void  joint_motion_test(VectorXd joint_angles_degree_offset,VectorXd origin_point_joint_test,VectorXd &target_point_joint_test,VectorXd &target_point_cartesian_test)
{

    VectorXd velocity_current_joint_test(6);	 // 当前速度,角度制
    VectorXd acceleration_current_joint_test(6);	 // 当前加速度,角度制
    MatrixXd trans_matrix;   
    // 设置目标位置角度值，从当前位置开始运动固定角度
    // target_point_joint_test存储目标点的关节角度
    target_point_joint_test(0) = origin_point_joint_test[0] + joint_angles_degree_offset[0];
    target_point_joint_test(1) = origin_point_joint_test[1] + joint_angles_degree_offset[1];
    target_point_joint_test(2) = origin_point_joint_test[2] + joint_angles_degree_offset[2];
    target_point_joint_test(3) = origin_point_joint_test[3] + joint_angles_degree_offset[3];
    target_point_joint_test(4) = origin_point_joint_test[4] + joint_angles_degree_offset[4];
    target_point_joint_test(5) = origin_point_joint_test[5] + joint_angles_degree_offset[5];
    // target_point_cartesian_test存储目标点的直角坐标
    g_general_6s->calc_forward_kin(target_point_joint_test, trans_matrix); //计算正解矩阵
    target_point_cartesian_test = g_general_6s->tr_2_MCS(trans_matrix);

    velocity_current_joint_test << 0, 0, 0, 0, 0, 0;		  // 设置当前速度
    acceleration_current_joint_test << 0, 0, 0, 0, 0, 0;		  // 设置当前加速度
    double Ts_joint_test = 0.001;					  // 设置运动周期
    double velocityPercent_joint_test = 10;					  // 设置速度百分比
    double accelerationPercent_joint_test = 10;					  // 设置加速度百分比
    double decelerationPercent_joint_test = 10;					  // 设置减速度百分比
    double jacobiPercent_joint_test = 10;					  // 设置雅可比速度百分比 ，这些参数对应的是什么
    
    //************************************ 计算关节角度插补 ********************************
    std::deque<double> trajectory_joint_test;       // 队列存储整个路径中对应六个关节角度的插值

    // 计算完整个运动过程的的六关节角度序列，存入trajectory_joint_test队列中
    g_general_6s->move_joint_interp(target_point_joint_test,
        origin_point_joint_test, velocity_current_joint_test, acceleration_current_joint_test, Ts_joint_test, velocityPercent_joint_test,
        accelerationPercent_joint_test, decelerationPercent_joint_test, jacobiPercent_joint_test, trajectory_joint_test);

    // for (int i = 0; i < trajectory_joint_test.size(); i++) {
    //     std::cout<<trajectory_joint_test[i]<<" ";
    // }

    if (!PowerStatus) // 判断使能状态
        NeedPowerOn = true;		  // 开启使能
    
    // 插补轨迹写入运动队列
    g_general_6s->add_angle_deque(trajectory_joint_test); // 设置运动轨迹，整个轨迹的关节角度序列

    return ;

}


/****************************************************************************/
VectorXd lining_motion_test(double x,double y,double z,VectorXd origin_point_angle_degree,VectorXd origin_point_cartesian_coordinate,VectorXd &target_point_joint_test,VectorXd &target_point_cartesian_coordinate)
{
    double velocity_current_rectangular;	       // 当前速度
    double acceleration_current_rectangular;	   // 当前加速度
    MatrixXd trans_matrix;                         // 存储正解矩阵   

    // 设置目标笛卡尔直角坐标，在起始笛卡尔直角坐标上平移所得
    target_point_cartesian_coordinate(0) = origin_point_cartesian_coordinate[0] + x;
    target_point_cartesian_coordinate(1) = origin_point_cartesian_coordinate[1] + y;
    target_point_cartesian_coordinate(2) = origin_point_cartesian_coordinate[2] + z;
    target_point_cartesian_coordinate(3) = origin_point_cartesian_coordinate[3] ;
    target_point_cartesian_coordinate(4) = origin_point_cartesian_coordinate[4] ;
    target_point_cartesian_coordinate(5) = origin_point_cartesian_coordinate[5] ;
    // 由目标笛卡尔直角坐标，通过逆解计算目标关节角度值
    trans_matrix = g_general_6s->rpy_2_tr(target_point_cartesian_coordinate);
    g_general_6s->calc_inverse_kin(trans_matrix,origin_point_angle_degree, target_point_joint_test);
    
    // for (int i = 0; i < target_point_cartesian_coordinate.size(); i++) 
    // {
    //     std::cout<<target_point_cartesian_coordinate[i]<<" "<<std::endl;
    // }
    velocity_current_rectangular = 0.0;		  // 设置当前速度
    acceleration_current_rectangular = 0.0;	  // 设置当前加速度
    double Ts_joint = 0.001;				  // 设置运动周期
    double maxVelocityLimit = 2000;		  // 设置最大直线速度
    double maxAccelerationLimit = 18000;	  // 设置最大直线加速度
    double maxDecelerationLimit = -18000;	  // 设置最大直线减速度
    double maxJerkLimit = 100;		  // 设置最大雅可比速度
    
    //************************************ 计算关节角度插补 ********************************
    std::deque<double> trajectory_line;       // 队列存储整个路径中对应六个关节角度的插值
    // 计算完整个运动过程的的六关节角度序列，存入trajectory_joint队列中
    g_general_6s->move_line_interp(target_point_cartesian_coordinate,
        origin_point_cartesian_coordinate, origin_point_angle_degree, velocity_current_rectangular, acceleration_current_rectangular, Ts_joint, maxVelocityLimit,
        maxAccelerationLimit, maxDecelerationLimit, maxJerkLimit, trajectory_line);
    if (!PowerStatus)    // 判断使能状态
        NeedPowerOn = 1; // 开启使能

    for (int i = 0; i < trajectory_line.size(); i++) 
    {
        std::cout<<trajectory_line[i]<<" ";
        if(i%6==5)
        printf("\n");
    }
    // 插补轨迹写入运动队列
    g_general_6s->add_angle_deque(trajectory_line); // 设置运动轨迹，整个轨迹的关节角度序列
    
    return target_point_cartesian_coordinate;
    //sleep(5);
    
}


void move_my_traj_test()
{
    VectorXd target_point_joint_test(6); ///目标位置,角度制
    VectorXd origin_point_joint_test(6); ///初始位置,角度制
    VectorXd vel_current_joint_test(6);	 ///当前速度,角度制
    VectorXd acc_current_joint_test(6);	 ///当前加速度,角度制
    double pos_cur_ang[6]={0};				 ///
    for (int i = 0; i < 6; i++)
    {
        pos_cur_ang[i] = g_general_6s->getActPositionAngle(i); ///获取当前位置角度值
    }
    for (int i = 0; i < 6; i++)
    {
        origin_point_joint_test(i) = pos_cur_ang[i]; ///当前位置作为起始位置
    }
    
    vel_current_joint_test << 0, 0, 0, 0, 0, 0;		  ///设置当前速度
    acc_current_joint_test << 0, 0, 0, 0, 0, 0;		  ///设置当前加速度
    double Ts_joint_test = 0.001;					  ///设置运动周期
    double velPerc_joint_test = 10;					  ///设置速度百分比
    double accPerc_joint_test = 10;					  ///设置加速度百分比
    double decPerc_joint_test = 10;					  ///设置减速度百分比
    double jerkPerc_joint_test = 10;					  ///设置雅可比速度百分比
    std::deque<double> trajectory_joint_test;
    // 导入数据到关节轨迹序列中
    string s;
    ofstream outf;
    ifstream inf;
    double qt; // 定义队列中间值
    // 加上初始点的偏移 /home/inexbot/data verified_traj
    inf.open("//home//inexbot//data//excited_traj_11_16//moka_excited_traj_11_16_50s_10times.txt"); 
    // inf.open("//home//inexbot//data//excited_traj_10_20//moka_excited_traj_10_20_verified_10s_30times.txt");          //特别注意，这里是：//  是双斜杠喔~~ 
    // inf.open("//home//inexbot//data//verified_traj_10_20//moka_excited_traj_10_20_verified_10s_15times.txt");          //特别注意，这里是：//  是双斜杠喔~~ 
    // inf.open("//home//inexbot//data//traj_11_1//moka_excited_traj_11_1_10_30.txt");          //特别注意，这里是：//  是双斜杠喔~~ 

    while (getline(inf, s))      //getline(inf,s)是逐行读取inf中的文件信息
    {
        outf << s << '\n';
        string objectInfo = s;
        istringstream objectISS(objectInfo);
        double q[6];
        objectISS >> q[0] >> q[1] >> q[2] >> q[3] >> q[4] >> q[5];
        for (int i = 0; i < 6; i++) {
	    // 增加当前位置的基础上进行加入 －　同时将弧度改为角度值
	    qt = q[i]*double(180)/M_PI ; // + pos_cur_ang[i],由于初始的角度不为零,所以实际上的点的位置直接给就行,不用加
            trajectory_joint_test.push_back(qt);
        }
        //cout << q[0] << ' '<< q[1] << ' ' << q[2] << ' ' << q[3] << ' ' << q[4] << ' ' << q[5] << endl;
    }
    inf.close();

    cout << "trajectory_joint_test.size() = " << trajectory_joint_test.size()/6 << endl;
    //cout << "joint" << trajectory_joint_test(6) << " " << trajectory_joint_test(600) << enbdl;
    
    if (!PowerStatus) ///判断使能状态
        NeedPowerOn=1;			  ///开启使能
        
    sleep(8);
    ///插补轨迹写入运动队列
    g_general_6s->set_angle_deque(trajectory_joint_test); ///设置运动轨迹
    count_start = 1;
    sleep(5);
    
    double cur_angle_double[6];
    //double cur_angle_tor[6];
    while (PowerStatus && !g_general_6s->get_angle_deque().empty() ) ///
    {
        for (int i = 0; i < 6; i++)
        {
            cur_angle_double[i] = g_general_6s->getActPositionAngle(i); ///
            //cur_angle_tor[i] = g_general_6s->get_actual_torque(i); ///
            //cur_angle_double[i] = g_general_6s->get_actual_position(actualInc[i],i);
        }
        printf("joint_move_test %lf %lf %lf %lf %lf %lf \n", cur_angle_double[0], cur_angle_double[1], cur_angle_double[2], cur_angle_double[3], cur_angle_double[4], cur_angle_double[5]);
        //printf("tor %lf %lf %lf %lf %lf %lf \n", cur_angle_tor[0], cur_angle_tor[1], cur_angle_tor[2], cur_angle_tor[3], cur_angle_tor[4], cur_angle_tor[5]);
		if (g_general_6s->get_angle_deque().empty() && PowerStatus) ///判断运动状态
			NeedPowerOff=1;	
        sleep(1);
        
    }
    count_start = 0;   
    // 存储数据
	//double cur_angle_double[6];
	// double cur_angle_vel[6];
	double cur_angle_tor[6];
	//打开文件
	// 打开文件
	FILE *outFile0 = fopen("/home/inexbot/data/excited_traj_11_16/data_i1.txt", "w");
	// FILE *outFile0 = fopen("/home/inexbot/data/verified_traj_10_20/data_i1.txt", "w");
	// FILE *outFile0 = fopen("/home/inexbot/data/traj_11_1/data_i1.txt", "w");


	FILE *outFile1 = fopen("/home/inexbot/data/excited_traj_11_16/data_o1.txt", "w");
	// FILE *outFile1 = fopen("/home/inexbot/data/verified_traj_10_20/data_o1.txt", "w");
	// FILE *outFile1 = fopen("/home/inexbot/data/traj_11_1/data_o1.txt", "w");


	// FILE *outFile2 = fopen("/home/inexbot/robot/data_o2.txt", "w");
	FILE *outFile3 = fopen("/home/inexbot/data/excited_traj_11_16/data_o3.txt", "w");
	// FILE *outFile3 = fopen("/home/inexbot/data/verified_traj_10_20/data_o3.txt", "w");
	// FILE *outFile3 = fopen("/home/inexbot/data/traj_11_1/data_o3.txt", "w");

    
	int len = trajectory_joint_test.size(),len1 = angle_deque_out.size();
	
	cout << "traj_output_len: " << len1/6 << endl;
	cout << " output_len-input_len : " << len1/6 - len/6 << endl;

	int k = 0;
	while(k<len)  ///循环检测使能状态
	{
		for(int i=0;i<6;i++)
		{
			cur_angle_double[i] = trajectory_joint_test[k+i];  /// 获取当前位置角度值
			// cur_angle_vel[i] = g_general_6s->get_actual_velocity(i);  /// 获取当前速度的值
			// cur_angle_tor[i] = trajectory_joint_torque_out[k+i]; /// 获取当前位置力矩
		}
		k = k+6;
		
		//写入数据
		fprintf(outFile0,"joint_move_test_angle %lf %lf %lf %lf %lf %lf \n",cur_angle_double[0],cur_angle_double[1],cur_angle_double[2],cur_angle_double[3],cur_angle_double[4],cur_angle_double[5]);
	}
	fclose(outFile0);

	k = 0;
	while(k<len1)  ///循环检测使能状态
	{
		for(int i=0;i<6;i++)
		{
			cur_angle_double[i] = angle_deque_out[k+i];  /// 获取当前位置角度值
			// cur_angle_vel[i] = g_general_6s->get_actual_velocity(i);  /// 获取当前速度的值
			cur_angle_tor[i] = tor_deque_out[k+i]; /// 获取当前位置力矩
		}
		k = k+6;
		// printf("joint_move_test_angle %lf %lf %lf %lf %lf %lf \n",cur_angle_double[0],cur_angle_double[1],cur_angle_double[2],cur_angle_double[3],cur_angle_double[4],cur_angle_double[5]);
		// printf("joint_move_test_vel %lf %lf %lf %lf %lf %lf \n",cur_angle_vel[0],cur_angle_vel[1],cur_angle_vel[2],cur_angle_vel[3],cur_angle_vel[4],cur_angle_vel[5]);
		// printf("tor %lf %lf %lf %lf %lf %lf \n",cur_angle_tor[0],cur_angle_tor[1],cur_angle_tor[2],cur_angle_tor[3],cur_angle_tor[4],cur_angle_tor[5]);
		
		//写入数据
		fprintf(outFile1,"joint_move_test_angle %lf %lf %lf %lf %lf %lf \n",cur_angle_double[0],cur_angle_double[1],cur_angle_double[2],cur_angle_double[3],cur_angle_double[4],cur_angle_double[5]);
		// fprintf(outFile2,"joint_move_test_vel %lf %lf %lf %lf %lf %lf \n",cur_angle_vel[0],cur_angle_vel[1],cur_angle_vel[2],cur_angle_vel[3],cur_angle_vel[4],cur_angle_vel[5]);
		fprintf(outFile3,"joint_move_test_tor %lf %lf %lf %lf %lf %lf \n",cur_angle_tor[0],cur_angle_tor[1],cur_angle_tor[2],cur_angle_tor[3],cur_angle_tor[4],cur_angle_tor[5]);

	}
	//关闭文件
	fclose(outFile1);
	// fclose(outFile2);
	fclose(outFile3);
	cout << "数据存储完成!" << endl;
    
    
}

void test_robot_move_demo()
{
    //robot->set_robot_parameter();
	//*******************************正解测试*******************************
    VectorXd pos_acs(6);
    pos_acs << 0.5, 0, 0, 0, 0, 0;  // 输入的关节角度,弧度制
    MatrixXd trans_matrix;  // 存储正解矩阵

    g_general_6s->calc_forward_kin(pos_acs, trans_matrix);  // 正解函数
    //**************************** 打印当前位置信息 ***************************
    //print_current_position(motor_parameter.encoder);        // 打印当前位置信息
    
    // **************************** 配置关节运动信息 ***************************
    double current_angle_double[6];
    VectorXd joint_angles_degree_offset(6);
    VectorXd joint_angles_degree_offset1(6);
    VectorXd joint_angles_degree_offset2(6);
    VectorXd joint_angles_degree_offset3(6);
    VectorXd joint_angles_degree_offset4(6);
    joint_angles_degree_offset1<< 90, 0, 65, 20, 90, 0;
    //joint_angles_degree_offset<< 0, 0, 0, 0, 90, 0;
    joint_angles_degree_offset2<< -20, 30, 25, 25, 5, -17;//70 30 
    joint_angles_degree_offset3<< 45, 0, 20, 0, 0, 0;
    joint_angles_degree_offset4<< -25, -30, -45, -25, -5, 17;
    //******************************** 运动测试 *******************************
    VectorXd position_joint_initial(6);     // 初始关节位置
    VectorXd target_point_joint_test(6);    // 目标关节位置
    VectorXd target_point_cartesian_test(6);      // 目标直角坐标
    //   1. 复位

    check_angle_queue_empty();
    get_joint_Position_initial(position_joint_initial);     // 读取初始时刻关节真实位置
    move_home_position(position_joint_initial);
    sleep(8);
    get_joint_Position_initial(position_joint_initial);
    joint_motion_test(joint_angles_degree_offset1,position_joint_initial,target_point_joint_test,target_point_cartesian_test);
    sleep(5);
    while(true){
    get_joint_Position_initial(position_joint_initial);
    joint_motion_test(joint_angles_degree_offset2,position_joint_initial,target_point_joint_test,target_point_cartesian_test);
    sleep(5);
    get_joint_Position_initial(position_joint_initial);
    joint_motion_test(joint_angles_degree_offset3,position_joint_initial,target_point_joint_test,target_point_cartesian_test);
    sleep(5);
    get_joint_Position_initial(position_joint_initial);
    joint_motion_test(joint_angles_degree_offset4,position_joint_initial,target_point_joint_test,target_point_cartesian_test);
    sleep(5);
    }
    // get_joint_Position_initial(position_joint_initial);     // 读取初始时刻关节真实位置
    // move_home_position(position_joint_initial);
    //    2. 检查复位的关节序列是否输出完毕
    //sleep(5);
    // check_angle_queue_empty();
    // //    3. 关节运动到指定姿势
    // get_joint_Position_initial(position_joint_initial);     // 读取复位以后关节真实位置
    //joint_motion_test(joint_angles_degree_offset2,position_joint_initial,target_point_joint_test,target_point_cartesian_test);
    // // sleep(5);
    // //    4. 开启上下直线运动
    // for (int i = 0; i<30; i++)
    // {
    //     lining_motion_test(0,0,150,target_point_joint_test,target_point_cartesian_test,target_point_joint_test,target_point_cartesian_test);
    //     lining_motion_test(0,0,-150,target_point_joint_test,target_point_cartesian_test,target_point_joint_test,target_point_cartesian_test);
    // }
    // //    4. 复位
    // move_home_position(target_point_joint_test);
    // //    5. 检查关节序列是否输出完毕
    // sleep(20);
    // check_angle_queue_empty();

}


void test_robot_func()//机器人运行
{
	///设置DH参数
	DH_param dh_example;
	dh_example.a[0] = 0.0; // L6 
	dh_example.a[1] = 0; // L2
	dh_example.a[2] = 249.356; // L3
	dh_example.a[3] = 220.574;
	dh_example.a[4] = 0.0;
	dh_example.a[5] = 0.0;
	dh_example.alpha[0] = M_PI * 0 / 180;
	dh_example.alpha[1] = M_PI * (-90) / 180;
	dh_example.alpha[2] = M_PI * 0 / 180;
	dh_example.alpha[3] = M_PI * 180 / 180;
	dh_example.alpha[4] = M_PI * 90 / 180;
	dh_example.alpha[5] = M_PI * 90 / 180;
	dh_example.d[0] = 176; // L1
	dh_example.d[1] = 162.968; // L7 
	dh_example.d[2] = -158;
	dh_example.d[3] = -106; // L4
	dh_example.d[4] = -106.21;
	dh_example.d[5] = 138.5; // L5
	dh_example.theta[0] = M_PI * 0 / 180;
	dh_example.theta[1] = M_PI * (-90) / 180;
	dh_example.theta[2] = M_PI * 0 / 180;
	dh_example.theta[3] = M_PI * (-90) / 180;
	dh_example.theta[4] = M_PI * 0 / 180;
	dh_example.theta[5] = M_PI * 0 / 180;
	//g_general_6s->set_DH_param(dh_example);
	///设置笛卡尔参数
	Decare_Para decare;
	decare.maxacc = 5;
	decare.maxdec = -5;
	decare.maxjerk = 10000;
	decare.maxvel = 3000;
	//g_general_6s->set_decare_param(decare);
	///设置电机参数
	Motor_Param motor_pa;
	motor_pa.encoder.reducRatio[0] = 1;
	motor_pa.encoder.reducRatio[1] = 1;
	motor_pa.encoder.reducRatio[2] = 1;
	motor_pa.encoder.reducRatio[3] = 1;
	motor_pa.encoder.reducRatio[4] = 1;
	motor_pa.encoder.reducRatio[5] = 1;
	
	// 设置角度零点偏移的 inc 参数偏差值 218.364258 143.217773 120.256348 275.188293 81.048889 126.521301
	// 240.235291 282.285461 66.478271 48.540344 225.788269 143.937378
    // 170.746765 350.859375 133.239441 279.904175 101.445007 11.054993 
	motor_pa.encoder.singleTurnEncoder[0] = 28.315887;
	motor_pa.encoder.singleTurnEncoder[1] = -39.305649;
	motor_pa.encoder.singleTurnEncoder[2] = 3.267746;
	motor_pa.encoder.singleTurnEncoder[3] = -88.783264;
	motor_pa.encoder.singleTurnEncoder[4] = 47.800827;
	motor_pa.encoder.singleTurnEncoder[5] = -129.713516;
	
	/*
	motor_pa.encoder.singleTurnEncoder[0] = 0;
	motor_pa.encoder.singleTurnEncoder[1] = 0;
	motor_pa.encoder.singleTurnEncoder[2] = 0;
	motor_pa.encoder.singleTurnEncoder[3] = 0;
	motor_pa.encoder.singleTurnEncoder[4] = 0;
	motor_pa.encoder.singleTurnEncoder[5] = 0;
	*/
	// 设置与关节参数模型一致就行
	motor_pa.encoder.direction[0] = -1;
	motor_pa.encoder.direction[1] = -1;
	motor_pa.encoder.direction[2] = 1;
	motor_pa.encoder.direction[3] = 1;
	motor_pa.encoder.direction[4] = 1;
	motor_pa.encoder.direction[5] = -1;

	// 额定正反转速,单位度/s
	// motor_pa.RatedVel_rpm[0] = 337.47;
	// motor_pa.RatedVel_rpm[1] = 218.51;
	// motor_pa.RatedVel_rpm[2] = 299.93;
	// motor_pa.RatedVel_rpm[3] = 252.11;
	// motor_pa.RatedVel_rpm[4] = 337.47;
	// motor_pa.RatedVel_rpm[5] = 337.60;
    motor_pa.RatedVel_rpm[0] = 49.5;
	motor_pa.RatedVel_rpm[1] = 49.5;
	motor_pa.RatedVel_rpm[2] = 49.5;
	motor_pa.RatedVel_rpm[3] = 34.6;
	motor_pa.RatedVel_rpm[4] = 34.6;
	motor_pa.RatedVel_rpm[5] = 34.6;



	for (int i = 0; i < 6; i++)
	{
		// deviation
		motor_pa.encoder.deviation[i] = 0;
		motor_pa.encoder.encoderResolution[i] = 19;
		// motor_pa.RatedVel_rpm[i] = 239;
		// 在 一轴为 4 二轴为 2.5 这里先不改
		motor_pa.maxAcc[i] =  1.0;
		motor_pa.maxDecel[i] = -1.0;
		motor_pa.maxRotSpeed[i] = 5000;
		motor_pa.RatedVel[i] = motor_pa.RatedVel_rpm[i] * 6 / motor_pa.encoder.reducRatio[i];
		motor_pa.DeRatedVel[i] = -motor_pa.RatedVel[i];
	}
    g_general_6s->set_param(motor_pa.encoder,motor_pa, dh_example, decare);
    teach_parameters_ready.store(true, std::memory_order_release);
    ///正解测试



}

int StartEC()
{

    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) {
        perror("mlockall failed");
        return -1;
    }

    // Survey without taking control. No other owner is touched.
    master=ecrt_open_master(0);
    if(!master)return -1;
    startup::Snapshot observed,initial;
    startup::Failure failed;
    if(!startup::acquire(master,observed,failed,nullptr,speed_expected_io())){
        failed.report();return -1;
    }
    if(ecrt_master_reserve(master)){
        fprintf(stderr,"Master already in use or reservation denied.\n");return -1;
    }

    domain1 = ecrt_master_create_domain(master);
    if (!domain1)
        return -1;

    // Create configuration for bus coupler
    for (int i = 0; i < num_; i++)
    {
    
    
      if(i == 0)
      {
        if (!(sc[i] = ecrt_master_slave_config(master, a[i], p[i], VID_PID3)))
        {
            fprintf(stderr, "Failed to get slave %d configuration.\n", i);
            return -1;
        }

        if (ecrt_slave_config_pdos(sc[i], EC_END, device3_syncs))
        {
            fprintf(stderr, "Failed to configure slave %d PDOs.\n", i);
            return -1;
        }
       }

      else if(i>0 && i<7)
      {
        if (!(sc[i] = ecrt_master_slave_config(master, a[i], p[i], VID_PID)))
        {
            fprintf(stderr, "Failed to get slave %d configuration.\n", i);
            return -1;
        }

        if (ecrt_slave_config_pdos(sc[i], EC_END, device_syncs))
        {
            fprintf(stderr, "Failed to configure slave %d PDOs.\n", i);
            return -1;
        }
       }
    //jiazhua
       else
       {
            if (!(sc[i] = ecrt_master_slave_config(master, a[i], p[i], VID_PID2)))
            {
                fprintf(stderr, "Failed to get slave %d configuration.\n", i);
                return -1;
            }

            if (ecrt_slave_config_pdos(sc[i], EC_END, device2_syncs))
            {
                fprintf(stderr, "Failed to configure slave %d PDOs.\n", i);
                return -1;
            }
        }
       
    }
    printf("*Success to configuring slave PDOs*\n");

    if (ecrt_domain_reg_pdo_entry_list(domain1, domain1_regs))
    {
        fprintf(stderr, "PDO entry registration failed!\n");
        return -1;
    }

    // configure SYNC signals for this slave
    for (int i = 0; i < num_; i++)
    {
        if(ecrt_slave_config_dc(sc[i], 0x0300, PERIOD_NS, PERIOD_NS/2, 0, 0))return -1;
    }

    const unsigned io_offsets[]={
        gripper_offset.write_output1,gripper_offset.led_mode,gripper_offset.transfer_enable,
        gripper_offset.transfer_serial_index,gripper_offset.transfer_serial_data,
        msc_offset.write_output_1_8,msc_offset.write_output_9_16,msc_offset.A_output1,
        msc_offset.A_output2,msc_offset.A_output3,msc_offset.A_output4};
    if(!startup::same_output_map(io_offsets,11))return -1;
    for(unsigned j=0;j<6;++j){
        const unsigned base=14*j;
        if(offset.ctrl_word[j]!=base||offset.target_position[j]!=base+2||
           offset.operation_mode[j]!=base+6||offset.status_word[j]!=base+7||
           offset.position_actual_value[j]!=base+9||offset.modes_of_operation[j]!=base+13)
            return -1;
    }
    // A second, exclusive survey closes the ownership race. No stale file
    // supplies live I/O, even when an upgrade supplied a comparison file.
    if(!startup::acquire(master,initial,failed,&observed,speed_expected_io())){
        failed.report();return -1;
    }
    printf("Activating master...\n");
    if (ecrt_master_activate(master))
        return -1;

    if (!(domain1_pd = ecrt_domain_data(domain1))) {
        return -1;
    }
    if(ecrt_domain_size(domain1)!=121||axis_clock_us()<initial.sampled_us||
       axis_clock_us()-initial.sampled_us>3000000){
        fprintf(stderr,"Unexpected domain size or expired startup snapshot.\n");return -1;
    }
    memcpy(domain1_pd+84,initial.io.data(),8);
    memcpy(domain1_pd+101,initial.io.data()+8,10);
    // First frame preserves aligned, enabled CSP axes; all others start at
    // control word zero. Never import an old target position.
    for(int j=0;j<6;++j){
        EC_WRITE_U16(domain1_pd+offset.ctrl_word[j],initial.initial_word(j));
        EC_WRITE_S8(domain1_pd+offset.operation_mode[j],CYCLIC_POSITION);
        EC_WRITE_S32(domain1_pd+offset.target_position[j],initial.actual[j]);
    }



    struct sched_param param = {};
    param.sched_priority = sched_get_priority_max(SCHED_FIFO);

    printf("Using priority %i.", param.sched_priority);
    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1) {
        perror("sched_setscheduler failed");return -1;
    }

    // for (int i = 0; i < 1; i++)
    // {
    //     ecrt_slave_config_sdo8(sc[0], 0x60C2, 1, 1);
    // }

    printf("Starting cyclic function.\n");
    cyclic_task(initial);
    return 0;

}

    /****************************************************************************/


int start_controller()
{
    g_general_6s = new General_6S();
    test_robot_func(); // Parameters only; no device opened and no saved target.
    StartupEndpoints endpoints;
    const int listener=speed_jog_prepare_server(speed_operator_uid());
    if(listener<0){fprintf(stderr,"Jog listener failed; no device opened.\n");return 2;}
    if(!endpoints.record("/run/axis-jog/owner.sock"))return 2;
    const int reset_listener=speed_reset_prepare(speed_operator_uid());
    if(reset_listener<0){close(listener);fprintf(stderr,"Reset listener failed; no device opened.\n");return 2;}
    if(!endpoints.record("/run/axis-jog/reset.sock"))return 2;
    // Original competition mapping: 0=open, 1=close on terminal output bit 0.
    const int gripper_listener=speed_gripper_prepare_server(speed_operator_uid(),SpeedGripperMapping{0x01,0,1});
    if(gripper_listener<0){close(listener);close(reset_listener);fprintf(stderr,"Gripper listener failed; no device opened.\n");return 2;}
    if(!endpoints.record("/run/axis-jog/gripper.sock"))return 2;
    const int power_listener=speed_power_prepare(speed_operator_uid());
    if(power_listener<0){close(listener);close(reset_listener);close(gripper_listener);return 2;}
    if(!endpoints.record("/run/axis-jog/servo-power.sock"))return 2;
    std::thread([listener]{speed_jog_run_server(listener,speed_operator_uid());}).detach();
    std::thread([reset_listener]{speed_reset_run(reset_listener,speed_operator_uid());}).detach();
    std::thread([gripper_listener]{speed_gripper_run_server(gripper_listener,speed_operator_uid());}).detach();
    std::thread([power_listener]{speed_power_run(power_listener,speed_operator_uid());}).detach();
    std::thread(speed_status_writer).detach();
    NeedPowerOn=true;
    // The calling thread owns the entire EtherCAT lifetime. A setup failure
    // returns before cyclic output; a server error never kills a running cycle.
    const int result=StartEC();
    if(master)ecrt_release_master(master);
    return result==0?0:2;
}

int main(int argc, char* argv[])
{
    const int parsed=speed_entry(argc,argv);
    if(parsed!=1)return parsed==0?0:2;
    return start_controller();
}
