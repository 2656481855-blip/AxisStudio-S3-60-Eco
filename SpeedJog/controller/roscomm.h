#ifndef ROS_COMM_H_
#define ROS_COMM_H_


#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <iostream>
#include<sys/types.h>
#include <thread>
#include <mutex>
#include "general_6s.h"


#define SENDMAXBUF 128
#define RECVMAXBUF 16384
//header
const int ROS_MSG_TYPE_INVALID = 0;
const int ROS_MSG_TYPE_JOINT = 10;  //joint - position feedback
const int ROS_MSG_TYPE_JOINT_TRAJ_PT = 11;  //joint - trajectory - point(for path downloading)
const int ROS_MSG_TYPE_STATUS = 13;  //robot status message(for reporting the robot state)

const int ROS_COM_TYPE_TOPIC = 1;
const int ROS_COM_TYPE_SRV_REQ = 2;
const int ROS_COM_TYPE_SRV_REPLY  = 3;

const int ROS_REPLY_TYPE_INVALID = 0;
const int ROS_REPLY_TYPE_SUCCESS = 1;
const int ROS_REPLY_TYPE_FAILURE = 2;
//Other message constants
//const int ROS_MSG_MAX_JOINTS  = 10;  //from joint_data.h

struct ROS_msg_header
{
	int msg_length;
	int msg_type;
	int comm_type;
	int reply_code;
};
struct robjoint
{
	float rax_1;
	float rax_2;
	float rax_3;
	float rax_4;
	float rax_5;
	float rax_6;
};
struct extjoint
{
	float eax_a;
	float eax_b;
	float eax_c;
	float eax_d;

};

struct ROS_msg
{
	struct ROS_msg_header header;
	char data[SENDMAXBUF];


};
struct ROS_msg_joint_data
{
	struct ROS_msg_header header;
	int sequence_id;
	struct robjoint joints;
	struct extjoint ext_axes;
};
struct msg_joint_data
{
	struct ROS_msg_header header;
	int robot_id;
	int sequence_id;
	int valid_fields;
	float time;
	struct robjoint joints;
	struct extjoint ext_axes;
	struct robjoint rob_vel;
	struct extjoint ext_vel;
	struct robjoint rob_acc;
	struct extjoint ext_acc;


};
struct ROS_msg_robot_status
{
	struct ROS_msg_header header;
	int sequence_id;
	int drives_powered;
	int e_stopped;
	int error_code;
	int in_error;
	int in_motion;
	int mode;
	int motion_possible;
};


int start_roscomm();

#endif /*ROS_COMM_H_ */
