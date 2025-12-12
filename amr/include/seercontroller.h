#ifndef _SEER_CONTROLLER_H_
#define _SEER_CONTROLLER_H_

#include <iostream>
#include <sstream>
#include <stdint.h>
#include <string>
#include <list>
#include <vector>
#include <unistd.h>

#include <sys/time.h>
#include <errno.h>
#include <signal.h>
#include <arpa/inet.h>
#include <sys/socket.h>

#include <thread>
#include <mutex>
#include <condition_variable>
#include <chrono>

#include <cstring>
#include <arpa/inet.h>
#include <algorithm>

#include <jsoncpp/json/json.h>
#include <random>

#define SRC_BUFFER_SIZE_RECV 4096
#define SRC_TIMEOUT_RECV 10 // us
#define SRC_PERIOD_COMMUNICATE 10 // ms

using namespace std;

enum SRC_API_NUMBER
{
    // 
    ROBOT_STATUS_BINS_REQ                = 1803,
    ROBOT_STATUS_INFO_REQ                = 1000,
    ROBOT_STATUS_RUN_REQ                 = 1002,
    ROBOT_STATUS_LOC_REQ                 = 1004,
    ROBOT_STATUS_SPEED_REQ               = 1005,
    ROBOT_STATUS_BLOCK_REQ               = 1006,
    ROBOT_STATUS_ENCODER_REQ             = 1018,
    ROBOT_STATUS_BATTERY_REQ             = 1007,
    ROBOT_STATUS_MODBUS_REQ              = 1071,
    ROBOT_STATUS_MOTOR_REQ               = 1040,
    ROBOT_STATUS_LASER_REQ               = 1009,
    ROBOT_STATUS_SLAM_REQ                = 1025,
    ROBOT_STATUS_AREA_REQ                = 1011,
    ROBOT_STATUS_EMERGENCY_REQ           = 1012,
    ROBOT_STATUS_IO_REQ                  = 1013,
    ROBOT_STATUS_IMU_REQ                 = 1014,
    ROBOT_STATUS_RFID_REQ                = 1015,
    ROBOT_STATUS_ULTRASONIC_REQ          = 1016,
    ROBOT_STATUS_PGV_REQ                 = 1017,
    ROBOT_STATUS_TASK_REQ                = 1020,
    ROBOT_STATUS_TASK_STATUS_PACKAGE_REQ = 1110,
    ROBOT_STATUS_RELOC_REQ               = 1021,
    ROBOT_STATUS_LOADMAP_REQ             = 1022,
    ROBOT_STATUS_JACK_REQ                = 1027,
    ROBOT_STATUS_FORK_REQ                = 1028,
    ROBOT_STATUS_ROLLER_REQ              = 1029,
    ROBOT_STATUS_ALARM_REQ               = 1050,
    ROBOT_STATUS_ALL1_REQ                = 1100,
    ROBOT_STATUS_ALL2_REQ                = 1101,
    ROBOT_STATUS_ALL3_REQ                = 1102,
    ROBOT_STATUS_CURRENT_LOCK_REQ        = 1060,
    ROBOT_STATUS_MAP_REQ                 = 1300,
    ROBOT_STATUS_STATION_REQ             = 1301,
    ROBOT_STATUS_MAPMD5_REQ              = 1302,
    ROBOT_STATUS_GET_PATH_REQ            = 1303,
    ROBOT_STATUS_CALIB_SUPPORT_LIST_REQ  = 1509,
    ROBOT_STATUS_CALIB_STATUS_REQ        = 1510,
    ROBOT_STATUS_CALIB_DATA_REQ          = 1511,
    ROBOT_STATUS_PARAMS_REQ              = 1400,
    ROBOT_STATUS_MODEL_REQ               = 1500,
    ROBOT_STATUS_UPLOADFILE_REQ          = 1799,
    ROBOT_STATUS_DOWNLOADFILE_REQ        = 1800,
    ROBOT_STATUS_LISTFILE_REQ            = 1798,
    ROBOT_STATUS_SCRIPT_INFO_REQ         = 1506,
    ROBOT_STATUS_SCRIPT_DETAILSLIST_REQ  = 1507,
    ROBOT_STATUS_SCRIPT_ARGS_REQ         = 1508,
    ROBOT_STATUS_TRANSPARENT_DATA_REQ    = 1900,
    ROBOT_STATUS_ARMCALCULATE_REQ        = 1670,
    ROBOT_STATUS_ARMSTATUS_REQ           = 1669,
    ROBOT_STATUS_ARMMOVE_REQ             = 1673,
    ROBOT_STATUS_ARMTASK_REQ             = 1671,
    ROBOT_STATUS_ARMOPERATION_REQ        = 1674,
    ROBOT_STATUS_RECOFILES_REQ           = 1676,
    ROBOT_STATUS_CLOUDPROJECTION_REQ     = 1675,
    ROBOT_STATUS_STARTBATTERYSCRIPT_REQ  = 1901,
    ROBOT_STATUS_STOPBATTERYSCRIPT_REQ   = 1902,
    ROBOT_STATUS_STARTDMXSCRIPT_REQ      = 1903,
    ROBOT_STATUS_STOPDMXSCRIPT_REQ       = 1904,
    ROBOT_STATUS_CANFRAME_REQ            = 1750,
    ROBOT_STATUS_3DTAG_REQ               = 1665,
    ROBOT_STATUS_GNSSCHECK_REQ           = 1760,
    ROBOT_STATUS_GNSS_LIST_REQ           = 1761,
    ROBOT_STATUS_SOUND_REQ               = 1850,
    ROBOT_STATUS_JOYSTICK_KEYMAP_REQ     = 1852,
    // 
    ROBOT_TASK_GOTARGET_REQ             = 3051,
    ROBOT_TASK_GOTARGETLIST_REQ         = 3066,
    ROBOT_TASK_TRANSLATE_REQ            = 3055,
    ROBOT_TASK_TURN_REQ                 = 3056,
    ROBOT_TASK_CIRCULAR_REQ             = 3058,
    ROBOT_TASK_PATH_REQ                 = 3059,
    ROBOT_TASK_SPIN_REQ                 = 3057,
    ROBOT_TASK_PAUSE_REQ                = 3001,
    ROBOT_TASK_RESUME_REQ               = 3002,
    ROBOT_TASK_CANCEL_REQ               = 3003,
    ROBOT_TASKLIST_STATUS_REQ           = 3101,
    ROBOT_TASKLIST_LIST_REQ             = 3115,
    ROBOT_TASKLIST_NAME_REQ             = 3106,
    ROBOT_TASK_TARGET_PATH_REQ          = 3053,
    ROBOT_TASK_CLEARTARGETLIST_REQ      = 3067,
    ROBOT_TASK_SAFECLEARMOVEMENTS_REQ   = 3068,
    // 
    ROBOT_CONFIG_UPLOADMAP_REQ              = 4010,
    ROBOT_CONFIG_LOCK_REQ                   = 4005,
    ROBOT_CONFIG_UNLOCK_REQ                 = 4006,
    ROBOT_CONFIG_ULTRASONIC_REQ             = 4130,
    ROBOT_CONFIG_CLEAR_GOODSSHAPE_REQ       = 4356,
    ROBOT_CONFIG_SET_SHELFSHAPE_REQ         = 4357,
    ROBOT_CONFIG_SET_GNSS_ROVER_REQ         = 4462,
    ROBOT_CONFIG_SET_GNSS_BAUDRATE_REQ      = 4461,
    ROBOT_CONFIG_SEND_CANFRAME_REQ          = 4400,
    ROBOT_CONFIG_RESET_GNSS_REQ             = 4460,
    ROBOT_CONFIG_REMOVEOBSTACLE_REQ         = 4352,
    ROBOT_CONFIG_REMOVEMAP_REQ              = 4012,
    ROBOT_CONFIG_SETPARAMS_REQ              = 4100,
    ROBOT_CONFIG_SAVEPARAMS_REQ             = 4101,
    ROBOT_CONFIG_RELOADPARAMS_REQ           = 4102,
    ROBOT_CONFIG_PUSH_REQ                   = 4091,
    ROBOT_CONFIG_MOTOR_CLEAR_FAULT_REQ      = 4151,
    ROBOT_CONFIG_MOTOR_CALIB_REQ            = 4150,
    ROBOT_CONFIG_MODEL_REQ                  = 4200,
    ROBOT_CONFIG_DOWNLOADMAP_REQ            = 4011,
    ROBOT_CONFIG_UPLOADSCRIPT_REQ           = 4021,
    ROBOT_CONFIG_DOWNLOADSCRIPT_REQ         = 4022,
    ROBOT_CONFIG_REMOVESCRIPT_REQ           = 4023,
    ROBOT_CONFIG_3DTAGMAPPING_REQ           = 4353,
    ROBOT_CONFIG_DI_REQ                     = 4140,
    ROBOT_CONFIG_CALIB_PUSH_DATA_REQ        = 4201,
    ROBOT_CONFIG_CALIB_CONFIRM_REQ          = 4202,
    ROBOT_CONFIG_CALIB_CLEAR_REQ            = 4203,
    ROBOT_CONFIG_CALIB_CLEAR_ALL_REQ        = 4209,
    ROBOT_CONFIG_SETWARNING_REQ             = 4802,
    ROBOT_CONFIG_CLEARWARNING_REQ           = 4803,
    ROBOT_CONFIG_SETERROR_REQ               = 4800,
    ROBOT_CONFIG_CLEARALLERRORS_REQ         = 4009,
    ROBOT_CONFIG_CLEAR_ODO_REQ              = 4450,
    ROBOT_CONFIG_CLEARERROR_REQ             = 4801,
    ROBOT_CONFIG_ADDOBSTACLE_REQ            = 4350,
    ROBOT_CONFIG_ADDGOBSTACLE_REQ           = 4351,
    ROBOT_CONFIG_JOYSTICK_BIND_KEYMAP_REQ   = 4470,
    // 
    ROBOT_OTHER_DOWNLOAD_AUDIO_REQ                 = 6031,
    ROBOT_OTHER_UPLOAD_AUDIO_REQ                   = 6030,
    ROBOT_OTHER_SET_MODBUS_REQ                     = 6086,
    ROBOT_OTHER_WRITE_PERIPHERAL_DATA_REQ          = 6049,
    ROBOT_OTHER_UPDATE_TRANSPARENT_DATA_REQ        = 6900,
    ROBOT_OTHER_BIN_DETECT_REQ                     = 6901,
    ROBOT_OTHER_STOP_FORK_REQ                      = 6041,
    ROBOT_OTHER_STOP_AUDIO_REQ                     = 6012,
    ROBOT_OTHER_SOFTEMC_REQ                        = 6004,
    ROBOT_OTHER_SETVDI_REQ                         = 6020,
    ROBOT_OTHER_SETRELAY_REQ                       = 6003,
    ROBOT_OTHER_SETDOS_REQ                         = 6002,
    ROBOT_OTHER_SETDO_REQ                          = 6001,
    ROBOT_OTHER_SETCHARGINGRELAY_REQ               = 6005,
    ROBOT_OTHER_SET_MOTOR_ENABLE_REQ               = 6201,
    ROBOT_OTHER_SET_FORK_HEIGHT_REQ                = 6040,
    ROBOT_OTHER_ROLLER_STOP_REQ                    = 6067,
    ROBOT_OTHER_ROLLER_LEFT_UNLOAD_REQ             = 6062,
    ROBOT_OTHER_ROLLER_RIGHT_UNLOAD_REQ            = 6064,
    ROBOT_OTHER_ROLLER_RIGHT_ROLL_REQ              = 6054,
    ROBOT_OTHER_ROLLER_RIGHT_PRE_LOAD_REQ          = 6066,
    ROBOT_OTHER_ROLLER_RIGHT_LOAD_REQ              = 6063,
    ROBOT_OTHER_ROLLER_LEFT_ROLL_REQ               = 6053,
    ROBOT_OTHER_ROLLER_LEFT_RIGHT_INVERSE_REQ      = 6068,
    ROBOT_OTHER_ROLLER_LEFT_PRE_LOAD_REQ           = 6065,
    ROBOT_OTHER_ROLLER_LEFT_LOAD_REQ               = 6061,
    ROBOT_OTHER_ROLLER_FRONT_UNLOAD_REQ            = 6056,
    ROBOT_OTHER_ROLLER_FRONT_ROLL_REQ              = 6051,
    ROBOT_OTHER_ROLLER_FRONT_PRE_LOAD_REQ          = 6057,
    ROBOT_OTHER_ROLLER_FRONT_LOAD_REQ              = 6055,
    ROBOT_OTHER_ROLLER_FRONT_BACK_INVERSE_REQ      = 6069,
    ROBOT_OTHER_ROLLER_BACK_UNLOAD_REQ             = 6059,
    ROBOT_OTHER_ROLLER_BACK_ROLL_REQ               = 6052,
    ROBOT_OTHER_ROLLER_BACK_PRE_LOAD_REQ           = 6060,
    ROBOT_OTHER_ROLLER_BACK_LOAD_REQ               = 6058,
    ROBOT_OTHER_RESUME_AUDIO_REQ                   = 6011,
    ROBOT_OTHER_RESET_CARGO_REQ                    = 6080,
    ROBOT_OTHER_PLAY_AUDIO_REQ                     = 6000,
    ROBOT_OTHER_PAUSE_AUDIO_REQ                    = 6010,
    ROBOT_OTHER_JACK_UNLOAD_REQ                    = 6071,
    ROBOT_OTHER_JACK_STOP_REQ                      = 6072,
    ROBOT_OTHER_JACK_SET_HEIGHT_REQ                = 6073,
    ROBOT_OTHER_JACK_LOAD_REQ                      = 6070,
    ROBOT_OTHER_HOOK_UNLOAD_REQ                    = 6083,
    ROBOT_OTHER_HOOK_LOAD_REQ                      = 6082,
    ROBOT_OTHER_CALIBRATE_REQ                      = 6110,
    ROBOT_OTHER_ENDCALIBRATE_REQ                   = 6111,
    ROBOT_OTHER_CALIB_RESULT_REQ                   = 6112,
    ROBOT_OTHER_CALIB_ALLINONE2_REQ                = 6115,
    ROBOT_OTHER_SLAM_REQ                           = 6100,
    ROBOT_OTHER_ENDSLAM_REQ                        = 6101,
    ROBOT_OTHER_SET_CONTAINER_GOODS_REQ            = 6804,
    ROBOT_OTHER_CLEAR_GOODS_REQ                    = 6801,
    ROBOT_OTHER_CLEAR_CONTAINER_REQ                = 6802,
    ROBOT_OTHER_CLEAR_ALL_CONTAINERS_GOODS_REQ     = 6803,
    ROBOT_OTHER_AUDIO_LIST_REQ                     = 6033,
    ROBOT_OTHER_REPLAY_REQ                         = 6910,
    //
    ROBOT_CONTROL_RELOC_REQ                        = 2002,
    ROBOT_CONTROL_MOTION_REQ                       = 2010,
    ROBOT_CONTROL_CONFIRM_REQ                      = 2003,
};

enum SRC_PORT_SERVER_API
{
    SRC_PORT_STATUS = 19204,
    SRC_PORT_CONTROL_API = 19205,
    SRC_PORT_NAV_API = 19206,
    SRC_PORT_CONFIG_API = 19207,
    SRC_PORT_OTHER_API = 19210,
};

#pragma pack(push, 1)
struct ProtocolHeader {
    uint8_t  m_sync;
    uint8_t  m_version;
    uint16_t m_number;
    uint32_t m_length;
    uint16_t m_type;
    uint8_t  m_reserved[6];
};
#pragma pack(pop)


typedef struct
{
    /* data */
    int32_t len_buf;
    uint8_t *buf;
} Buffer_Data_Structure;

typedef struct
{
    /* data */
    uint16_t server_port;
    uint16_t timeout;

    Buffer_Data_Structure buffer_tx_struct;
    Buffer_Data_Structure buffer_rx_struct;
    

    mutex mutex_buffer_tx;
    condition_variable cond_buffer_tx;

    mutex mutex_buffer_rx;
    condition_variable cond_buffer_rx;
} Server_Info_Structure;


class SeerController
{
private:
    /* data */
    string src_ip;
    bool isConnected;
    list<string> status_keys;

    Server_Info_Structure status_server_info_struct;
    Server_Info_Structure navigate_server_info_struct;
    Server_Info_Structure control_server_info_struct;
    Server_Info_Structure other_server_info_struct;

    Json::Value seer_status;

    void serializeProtocolHeader(const ProtocolHeader &header, uint8_t *buffer);
    void encode_data_send(uint8_t **buf_send,uint32_t &len_buf_send,uint8_t *buf_data,uint32_t len_data,SRC_API_NUMBER api_type_req,uint16_t serial_number_req);
    string decode_data_recv(uint8_t *buf_recv_raw,uint16_t serial_number_req,SRC_API_NUMBER api_type_req);
    void threadCommunicateSrcFunc(Server_Info_Structure *info);
    bool requestServer(Server_Info_Structure *info,uint8_t *request_data, uint32_t length,SRC_API_NUMBER api_type_req);
    uint32_t random_u32(uint32_t max_value);
public:
    SeerController(string src_ip);
    ~SeerController();
    bool srcIsConnected(void);
    list<string> getStatusKeys(void);
    bool addStatusKey(string key);
    bool startCommunication(void);

    // status api
    bool requestAllStatusSrc(void);
    Json::Value getAllStatusSrc(void);

    // navigation api
    bool navigation(string Point);
    bool navigation(std::string source_point,std::list<string> list_point);
    bool cancelNavigation(void);
    bool resumeNavigation(void);
    bool pauseNavigation(void);

    // control api
    bool confirmCorrectLocation(void);
    bool relocation(float x,float y,float angle,float length);
    bool openLoopMotion(float vx,float vy, float w,float duration);
};

#endif
