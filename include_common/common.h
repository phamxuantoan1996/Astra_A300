#ifndef _COMMON_AMR_H_
#define _COMMON_AMR_H_

#pragma once
#include <cstdint>
#include <semaphore.h>
#include <string>

#define SHM_AMR_STATE_NAME "/shm_amr_status"   // tên SHM (posix name)
#define SHM_AMR_COMMAND_NAME "shm_amr_command"

constexpr size_t AMR_STATUS_MAX_PAYLOAD = 1024 * 5; //
constexpr size_t AMR_COMMAND_MAX_PAYLOAD = 768; //
constexpr size_t MISSION_REQ_SIZE = 1024;
constexpr size_t SEER_STATE_SIZE = 1024*3;
constexpr uint64_t SHM_AMR_STATE_MAGIC = 0xA5A5A5A5A5A5A5A5ULL;
constexpr uint64_t SHM_AMR_COMMAND_MAGIC = 0x1111111111111111ULL;

enum ROBOT_STATE {
    ROBOT_STATE_NONE,ROBOT_STATE_IDLE,ROBOT_STATE_ACTIVE,ROBOT_STATE_STOP,ROBOT_STATE_ERROR
};

enum MISSION_STATE {
    MISSION_STATE_NONE,MISSION_STATE_RUNNING,MISSION_STATE_COMPLETE,MISSION_STATE_CANCEL,MISSION_STATE_SUSPEND
};

enum LIFT_LEVEL {
    LIFT_NONE,LIFT_LEVEL_0,LIFT_LEVEL_1
};

enum COMMODITY_STATE {
    COMMODITY_NONE,COMMODITY_AVAI,COMMODITY_UNAVAI
};

enum MISSION_ERROR_CODE {
    MISSION_ERROR_NONE,MISSION_ERROR_EMC,MISSION_ERROR_QRCODE,MISSION_ERROR_LIFT,MISSION_ERROR_PATH
};

enum WORK_MODE {
    MANUAL,AUTO
};

// signal control amr
struct AMR_Relocation_Data_Structure
{
    /* data */
    float x;
    float y;
    float angle;
    float length;
    bool valid;
};

struct AMR_Motion_Data_Structure
{
    /* data */
    float vx;
    float vy;
    float vangle;
    float duration;
    bool valid;
};

struct AMR_Signal_Structure
{
    /* data */
    bool signal_cancel;
    bool signal_pause_manual;
    bool signal_pause_auto;
    bool signal_resume_manual;
    bool signal_resume_auto;
    AMR_Relocation_Data_Structure signal_relocation;
    AMR_Motion_Data_Structure signal_motion;
};

// mission code

struct Mission_Info_Request_Structure
{
    /* data */
    bool valid;
    char mission_req[MISSION_REQ_SIZE];
    bool confirm_mission;
};


// state of amr
struct Mission_Info_Response_Structure
{
    /* data */
    int32_t mission_code;
    int32_t action_index;
    MISSION_STATE mission_state;
    MISSION_ERROR_CODE mission_error_code;
};

struct AMR_State_Structure
{
    /* data */
    char seer_state[SEER_STATE_SIZE];
    COMMODITY_STATE commodity_state;
    LIFT_LEVEL lift_state;
    ROBOT_STATE robot_state;
    Mission_Info_Response_Structure mission_response;
};

struct AMR_Command_Structure
{
    /* data */
    AMR_Signal_Structure amr_signal;
    Mission_Info_Request_Structure amr_mission;
};

struct SharedBlockAMRState {
    uint64_t magic;     // == SHM_MAGIC when fully initialized
    pthread_mutex_t   rw_mutex;   // unnamed semaphore: protects writer vs readers (1 = free)
    pthread_mutex_t   rc_mutex;   // unnamed semaphore: protects read_count
    uint64_t version;   // incremented by writer each restart (optional)
    int32_t  read_count;
    uint32_t len;
    char data[AMR_STATUS_MAX_PAYLOAD];
};

struct SharedBlockAMRCommand {
    uint64_t magic;     // == SHM_MAGIC when fully initialized
    pthread_mutex_t   rw_mutex;   // unnamed semaphore: protects writer vs readers (1 = free)
    pthread_mutex_t   rc_mutex;   // unnamed semaphore: protects read_count
    uint64_t version;   // incremented by writer each restart (optional)
    int32_t  read_count;
    uint32_t len;
    char data[AMR_STATUS_MAX_PAYLOAD];
};

#endif