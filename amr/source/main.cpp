#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <signal.h>
#include <cstring>
#include <iostream>
#include <thread>
#include <mutex>
#include <chrono>
#include <atomic>
#include <cerrno>
#include <list>

#include <jsoncpp/json/json.h>
#include <sstream>
#include "common.h"
#include <httplib.h>

#include <seercontroller.h>

#define AMR_CONTROL_LIFT_PAUSE 1
#define AMR_CONTROL_LIFT_UP 2
#define AMR_CONTROL_LIFT_DOWN 3

SeerController robot("192.168.192.5");

SharedBlockAMRCommand* shm_amr_command = nullptr;
int shm_amr_command_fd = -1;
SharedBlockAMRState* shm_amr_state = nullptr;
int shm_amr_state_fd = -1;
std::atomic<bool> running{true};

Json::Value amr_mission_req;
Json::Value amr_control_signal;
Json::Value amr_relocation_signal;
Json::Value amr_motion_signal;
Json::Value amr_mission_response;
Json::Value amr_hardware_info;
ROBOT_STATE robot_state = ROBOT_STATE_NONE;
uint16_t board_state[10];

Json::Value seer_state_json;
std::mutex mutex_seer_state;
// std::string SeerStr = R"(
//                         {"DI":[{"id":0,"source":"normal","status":false,"valid":true},{"id":1,"source":"normal","status":false,"valid":true},{"id":2,"source":"normal","status":true,"valid":true},{"id":3,"source":"normal","status":true,"valid":true},{"id":5,"source":"normal","status":false,"valid":true},{"id":6,"source":"normal","status":false,"valid":true},{"id":7,"source":"normal","status":false,"valid":true},{"id":8,"source":"normal","status":false,"valid":true},{"id":9,"source":"normal","status":false,"valid":true},{"id":10,"source":"virtual","status":false,"valid":true}],
//                         "angle":0.52639999999999998,
//                         "area_ids":[1,2,3],
//                         "battery_level":0.70999999999999996,
//                         "block_reason":1,
//                         "blocked":true,
//                         "charging":false,
//                         "confidence":0.59330000000000005,
//                         "create_on":"2025-11-06T15:24:11.589Z",
//                         "current_map":"aizobo",
//                         "current_station":"CP4",
//                         "emergency":false,
//                         "errors":[{"52200":1762413837,"desc":"robot is blocked","times":1}],
//                         "last_station":"CP4",
//                         "reloc_status":1,
//                         "ret_code":0,
//                         "target_dist":3.4793868718092797,
//                         "target_id":"LM7",
//                         "task_status":2,
//                         "unfinished_path":["LM7","LM8","LM5"],
//                         "voltage":49.100000000000001,
//                         "vx":-0.0001,
//                         "vy":-0,
//                         "x":-11.1654,
//                         "y":-0.16689999999999999}
//                     )";

std::list<std::string> gen_path(std::string source,std::string target)
{
    std::list<std::string> paths;
    httplib::Client cli("http://127.0.0.1:7000");
    Json::Value root;
    root["source"] = source;
    root["target"] = target;

    Json::StreamWriterBuilder writer;
    std::string body = Json::writeString(writer, root);

    auto res = cli.Post("/gen_path", body, "application/json");

    if(res->status == 200)
    {
        Json::CharReaderBuilder reader;
        Json::Value response;
        std::string errs;
        std::istringstream ss(res->body);
        bool ok = Json::parseFromStream(reader, ss, &response, &errs);
        if(ok)
        {
            if(response["status"].asString() == "ok")
            {
                if(response["gen_path"].isArray())
                {
                    for(auto& item : response["gen_path"])
                    {
                        paths.push_back(item.asString());
                    }
                }
            }
        }
    }
    return paths;
}

bool checkContainArea(uint16_t area)
{
    if(seer_state_json["area_ids"].isArray())
    {
        for(auto& item : seer_state_json["area_ids"])
        {
            if(item.asString() == std::to_string(area))
            {
                return true;
            }
            std::cout << item << "\n";
        }
    }
    return false;
}

bool setLedRGB(uint8_t color)
{
    httplib::Client cli("http://127.0.0.1:9001");
    // Tạo JSON
    Json::Value root;
    root["start_address"] = 0;
    root["num_of_reg"] = 1;
    Json::Value value(Json::arrayValue);
    value.append(color);
    root["value"] = value;

    Json::StreamWriterBuilder writer;
    std::string body = Json::writeString(writer, root);

    // Gửi POST
    auto res = cli.Post("/holding_register", body, "application/json");

    if(res->status == 200)
    {
        Json::CharReaderBuilder reader;
        Json::Value response;
        std::string errs;
        std::istringstream ss(res->body);
        bool ok = Json::parseFromStream(reader, ss, &response, &errs);
        if(ok)
        {
            if(response["response"].asBool())
                return true;
        }
    }
    return false;
}

bool setControlBoard(uint8_t mission)
{
    httplib::Client cli("http://127.0.0.1:9001");
    // Tạo JSON
    Json::Value root;
    root["start_address"] = 1;
    root["num_of_reg"] = 1;
    Json::Value value(Json::arrayValue);
    value.append(mission);
    root["value"] = value;

    Json::StreamWriterBuilder writer;
    std::string body = Json::writeString(writer, root);

    // Gửi POST
    auto res = cli.Post("/holding_register", body, "application/json");

    if(res->status == 200)
    {
        Json::CharReaderBuilder reader;
        Json::Value response;
        std::string errs;
        std::istringstream ss(res->body);
        bool ok = Json::parseFromStream(reader, ss, &response, &errs);
        if(ok)
        {
            if(response["response"].asBool())
            return true;
        }
    }
    return false;
}

bool clearErrorBoard()
{
    httplib::Client cli("http://127.0.0.1:9001");
    // Tạo JSON
    Json::Value root;
    root["start_address"] = 7;
    root["num_of_reg"] = 1;
    Json::Value value(Json::arrayValue);
    value.append(1);
    root["value"] = value;

    Json::StreamWriterBuilder writer;
    std::string body = Json::writeString(writer, root);

    // Gửi POST
    auto res = cli.Post("/holding_register", body, "application/json");

    if(res->status == 200)
    {
        Json::CharReaderBuilder reader;
        Json::Value response;
        std::string errs;
        std::istringstream ss(res->body);
        bool ok = Json::parseFromStream(reader, ss, &response, &errs);
        if(ok)
        {
            if(response["response"].asBool())
                return true;
        }
    }
    return false;
}

void readStateBoard()
{
    httplib::Client cli("http://127.0.0.1:9001");
    // Gửi GET
    auto res = cli.Get("/input_register");

    if(res->status == 200)
    {
        Json::CharReaderBuilder reader;
        Json::Value root;
        std::string errs;
        std::istringstream ss(res->body);
        // std::cout << res->body << "\n";
        bool ok = Json::parseFromStream(reader, ss, &root, &errs);
        if(ok)
        {
            if(root["valid"].asBool() && root["value"].isArray())
            {
                Json::Value value = root["value"];
                for(uint8_t i = 0; i < 10; i++)
                {
                    board_state[i] = value[i].asInt();
                }
                if(board_state[5] == 1 && board_state[6] == 0)
                {
                    amr_hardware_info["lift"] = LIFT_LEVEL_1;
                } 
                else if(board_state[5] == 0 && board_state[6] == 1)
                {
                    amr_hardware_info["lift"] = LIFT_LEVEL_0;
                }
                else
                {
                    amr_hardware_info["lift"] = LIFT_NONE;
                }
            }
        }
    }
}

bool requestScanDataMatrix()
{
    httplib::Client cli("http://127.0.0.1:9002");
    // Tạo JSON
    Json::Value root;
    root["capture"] = true;

    Json::StreamWriterBuilder writer;
    std::string body = Json::writeString(writer, root);

    // Gửi POST
    auto res = cli.Post("/data_matrix", body, "application/json");

    if(res->status == 200)
    {
        Json::CharReaderBuilder reader;
        Json::Value response;
        std::string errs;
        std::istringstream ss(res->body);
        bool ok = Json::parseFromStream(reader, ss, &response, &errs);
        if(ok)
        {
            if(response["response"].asBool())
                return true;
        }
    }
    return false;
}

bool getQrCode(uint32_t &number)
{
    httplib::Client cli("http://127.0.0.1:9002");

    // Gửi GET
    auto res = cli.Get("/data_matrix");

    if(res->status == 200)
    {
        Json::CharReaderBuilder reader;
        Json::Value response;
        std::string errs;
        std::istringstream ss(res->body);
        bool ok = Json::parseFromStream(reader, ss, &response, &errs);
        if(ok)
        {
            if(response["valid"].asBool())
            {
                number = response["value"].asInt();
                return true;
            }
        }
    }
    return false;
}

bool checkTarget(std::string point)
{
    
    if(seer_state_json["task_status"].asInt() == 4 && seer_state_json["current_station"].asString() == point && seer_state_json["unfinished_path"].size() == 0)
    {
        return true;
    }
    return false;
}

void terminal_sig_callback(int) 
{ 
    running = false; 
}

void cleanup() 
{
    if (shm_amr_command && shm_amr_command != MAP_FAILED) 
        munmap(shm_amr_command, sizeof(SharedBlockAMRCommand));
    if (shm_amr_command_fd >= 0) 
        close(shm_amr_command_fd);

    if (shm_amr_state && shm_amr_state != MAP_FAILED) 
        munmap(shm_amr_state, sizeof(SharedBlockAMRState));
    if (shm_amr_state_fd >= 0) 
        close(shm_amr_state_fd);
    std::cout << "cleanup done (shm kept)\n";
}


void thread_read_write_amr_command_func()
{
    while (true)
    {
        // std::cout << "1\n";
        /* code */
        int r = pthread_mutex_lock(&shm_amr_command->rw_mutex);
        if (r == EOWNERDEAD) 
        {
            std::cerr << "shm amr command EOWNERDEAD on rw_mutex, recovering...\n";
            pthread_mutex_consistent(&shm_amr_command->rw_mutex);
        } 
        else if (r != 0) 
        {
            errno = r; 
            perror("pthread_mutex_lock rw in loop");
            break;
        }
        // std::cout << "read command for server\n";
        AMR_Command_Structure *p = (AMR_Command_Structure*)shm_amr_command->data;

        if (p->amr_signal.signal_cancel)
        {
            /* code */
            std::cout << "signal cancel\n";
            amr_control_signal["cancel"] = true;
            p->amr_signal.signal_cancel = false;
        }
        if (p->amr_signal.signal_pause_manual)
        {
            /* code */
            std::cout << "signal pause manual\n";
            amr_control_signal["pause_manual"] = true;
            p->amr_signal.signal_pause_manual = false;
        }
        if (p->amr_signal.signal_resume_manual)
        {
            /* code */
            std::cout << "signal resume manual\n";
            amr_control_signal["resume_manual"] = true;
            p->amr_signal.signal_resume_manual = false;
        }
        if (p->amr_signal.signal_relocation.valid && !amr_relocation_signal["valid"].asBool())
        {
            /* code */
            std::cout << "signal relocation\n";
            amr_relocation_signal["x"] = p->amr_signal.signal_relocation.x;
            amr_relocation_signal["y"] = p->amr_signal.signal_relocation.y;
            amr_relocation_signal["angle"] = p->amr_signal.signal_relocation.angle;
            amr_relocation_signal["length"] = p->amr_signal.signal_relocation.length;
            amr_relocation_signal["valid"] = true;
            p->amr_signal.signal_relocation.valid = false;
        }
        if (p->amr_signal.signal_motion.valid && !amr_motion_signal["valid"].isBool())
        {
            /* code */
            std::cout << "signal motion\n"; 
            amr_motion_signal["vx"] = p->amr_signal.signal_motion.vx;
            amr_motion_signal["vy"] = p->amr_signal.signal_motion.vy;
            amr_motion_signal["vangle"] = p->amr_signal.signal_motion.vangle;
            amr_motion_signal["duration"] = p->amr_signal.signal_motion.duration;
            amr_motion_signal["false"] = true;
            p->amr_signal.signal_motion.valid = false;
        }

        if(p->amr_mission.valid && std::string(p->amr_mission.mission_req).size() != 0 && !amr_mission_req["valid"].asBool())
        {
            /* code */
            std::cout << "server send mission\n";
            std::cout << std::string(p->amr_mission.mission_req) << std::endl;
            std::string jsonStr = std::string(p->amr_mission.mission_req);

            Json::Value mission;
            Json::CharReaderBuilder reader;
            std::string errs;
            std::istringstream ss(jsonStr);
            robot_state = ROBOT_STATE_ACTIVE;
            bool ok = Json::parseFromStream(reader, ss, &mission, &errs);
            // std::cout << "type : " << mission.type() << "\n";
            // std::cout << "mission : " << mission["mission_code"] << "\n";
            
            if (ok) 
            {
                amr_mission_req["valid"] = true;
                amr_mission_req["mission"] = mission;
            }
            else
            {
                robot_state = ROBOT_STATE_IDLE;
                cout << "mission invalid\n";
            }
            memset(p->amr_mission.mission_req,0,MISSION_REQ_SIZE);
            p->amr_mission.confirm_mission = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        if (pthread_mutex_unlock(&shm_amr_command->rw_mutex) != 0) 
        { 
            perror("pthread_mutex_unlock rw in loop"); 
            break; 
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void thread_excute_command_func()
{
    while (true)
    {
        /* code */
        // std::cout << "2\n";
        if(amr_mission_req["valid"].asBool())
        {
            std::cout << "amr excute mission\n";

            int mission_code = amr_mission_req["mission"]["mission_code"].asInt();
            bool mission_type = amr_mission_req["mission"]["mission_code"].asBool();
            
            std::list<Json::Value> task_list;

            int32_t action_index = 0;
            for(const auto &item : amr_mission_req["mission"]["mission_details"])
            {
                if(item["action_name"].asString() == "pick")
                {
                    if(item["qr_code"].asInt() > 0)
                    {
                        Json::Value task_nav_scan;
                        task_nav_scan["task_name"] = "navigation_scan";
                        task_nav_scan["target_point"] = item["point_in"];
                        task_nav_scan["action_index"] = action_index;

                        /*task scan*/
                        Json::Value task_scan;
                        task_scan["task_name"] = "scan";
                        task_scan["qr_code"] = item["qr_code"];
                        task_scan["point_in"] = item["point_in"];
                        /*--------*/

                        task_list.push_back(task_nav_scan);
                        task_list.push_back(task_scan);
                    }
                    

                    Json::Value task_nav_in;
                    task_nav_in["task_name"] = "navigation";
                    task_nav_in["target_point"] = item["point_in"];
                    task_nav_in["action_index"] = action_index;
                    
                    Json::Value task_pick;
                    task_pick["task_name"] = "pick";
                    task_pick["action_index"] = action_index;

                    Json::Value task_nav_out2;
                    task_nav_out2["task_name"] = "navigation";
                    task_nav_out2["target_point"] = item["point_out2"];
                    task_nav_out2["action_index"] = action_index;

                    Json::Value task_put;
                    task_put["task_name"] = "put";
                    task_put["action_index"] = action_index;

                    task_list.push_back(task_nav_in);
                    task_list.push_back(task_pick);
                    task_list.push_back(task_nav_out2);
                    task_list.push_back(task_put);
                }
                if(item["action_name"].asString() == "put")
                {
                    Json::Value task_nav_out1;
                    task_nav_out1["task_name"] = "navigation";
                    task_nav_out1["target_point"] = item["point_out1"];
                    task_nav_out1["action_index"] = action_index;

                    Json::Value task_pick;
                    task_pick["task_name"] = "pick";
                    task_pick["action_index"] = action_index;

                    Json::Value task_nav_in;
                    task_nav_in["task_name"] = "navigation";
                    task_nav_in["target_point"] = item["point_in"];
                    task_nav_in["action_index"] = action_index;
                    
                    Json::Value task_put;
                    task_put["task_name"] = "put";
                    task_put["action_index"] = action_index;

                    Json::Value task_nav_out2;
                    task_nav_out2["task_name"] = "navigation";
                    task_nav_out2["target_point"] = item["point_out2"];
                    task_nav_out2["action_index"] = action_index;

                    task_list.push_back(task_nav_out1);
                    task_list.push_back(task_pick);
                    task_list.push_back(task_nav_in);
                    task_list.push_back(task_put);
                    task_list.push_back(task_nav_out2);
                }
                if(item["action_name"].asString() == "navigation")
                {
                    Json::Value task_nav;
                    task_nav["task_name"] = "navigation";
                    task_nav["target_point"] = item["target_point"];
                    task_nav["action_index"] = action_index;
                    task_list.push_back(task_nav);
                }
                action_index++;
            }
            amr_mission_response["mission_error_code"] = MISSION_ERROR_NONE;
            amr_mission_response["mission_state"] = MISSION_STATE_RUNNING;
            amr_mission_response["mission_code"] = mission_code;
            for(const auto &task : task_list)
            {
                amr_mission_response["action_index"] = task["action_index"];
                if(task["task_name"] == "scan")
                {
                    int8_t number_scan = 3;
                    uint32_t qrcode = 0;
                    while (number_scan > 0)
                    {
                        while(!requestScanDataMatrix())
                        {
                            std::cout << "sending scan qrcode command\n";
                            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                        }
                        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                        while (!getQrCode(qrcode))
                        {
                            std::cout << "sending read qrcode command\n";
                            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                        }
                        if (qrcode != 0)
                        {
                            /* code */
                            break;
                        }
                        number_scan--;
                    }
                    std::cout << "qrcode : " << qrcode << std::endl;
                    if (qrcode != task["qr_code"].asInt())
                    {
                        /* code */
                        robot.cancelNavigation();
                        amr_mission_response["mission_error_code"] = MISSION_ERROR_QRCODE;
                        break;
                    }
                    else
                    {
                        robot.resumeNavigation();
                        while(!checkTarget(task["point_in"].asString()))
                        {
                            std::this_thread::sleep_for(std::chrono::milliseconds(100));
                        }
                    }

                }
                if(task["task_name"] == "pick")
                {

                    while (!setControlBoard(AMR_CONTROL_LIFT_UP))
                    {
                        /* code */
                        std::cout << "sending lift up command 1\n";
                        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                    }
                    while (board_state[1] != AMR_CONTROL_LIFT_UP)
                    {
                        /* code */
                        std::cout << "sending lift up command 2\n";
                        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                    }
                    while (board_state[5] == 0 && board_state[7] == 0)
                    {
                        /* code */
                        std::cout << "amr picking\n";
                        if(amr_control_signal["cancel"].asBool())
                        {
                            while (!setControlBoard(AMR_CONTROL_LIFT_PAUSE))
                            {
                                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                            }
                            break;
                        }
                        if(amr_control_signal["pause_manual"].asBool())
                        {
                            amr_mission_response["mission_state"] = MISSION_STATE_SUSPEND;
                            while (!setControlBoard(AMR_CONTROL_LIFT_PAUSE))
                            {
                                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                            }
                            amr_control_signal["pause_manual"] = false;
                        }
                        if(amr_control_signal["resume_manual"].asBool())
                        {
                            amr_mission_response["mission_state"] = MISSION_STATE_RUNNING;
                            while (!setControlBoard(AMR_CONTROL_LIFT_UP))
                            {
                                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                            }
                            amr_control_signal["resume_manual"] = false;
                        }
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                    while (board_state[1] == AMR_CONTROL_LIFT_UP)
                    {
                        /* code */
                        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                    }
                    if(board_state[7] == 1 || amr_control_signal["cancel"].asBool())
                    {
                        break;
                    }
                }
                if(task["task_name"] == "put")
                {
                    while (!setControlBoard(AMR_CONTROL_LIFT_DOWN))
                    {
                        /* code */
                        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                    }
                    while (board_state[1] != AMR_CONTROL_LIFT_DOWN)
                    {
                        /* code */
                        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                    }
                    while (board_state[6] == 0 && board_state[7] == 0)
                    {
                        /* code */
                        std::cout << "amr putting\n";
                        if(amr_control_signal["cancel"].asBool())
                        {
                            while (!setControlBoard(AMR_CONTROL_LIFT_PAUSE))
                            {
                                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                            }
                            break;
                        }
                        if(amr_control_signal["pause_manual"].asBool())
                        {
                            amr_mission_response["mission_state"] = MISSION_STATE_SUSPEND;
                            while (!setControlBoard(AMR_CONTROL_LIFT_PAUSE))
                            {
                                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                            }
                            amr_control_signal["pause_manual"] = false;
                        }
                        if(amr_control_signal["resume_manual"].asBool())
                        {
                            amr_mission_response["mission_state"] = MISSION_STATE_RUNNING;
                            while (!setControlBoard(AMR_CONTROL_LIFT_DOWN))
                            {
                                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                            }
                            amr_control_signal["resume_manual"] = false;
                        }
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                    while (board_state[1] == AMR_CONTROL_LIFT_DOWN)
                    {
                        /* code */
                        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                    }
                    if(board_state[7] == 1 || amr_control_signal["cancel"].asBool())
                    {
                        break;
                    }
                }
                if(task["task_name"] == "navigation_scan")
                {
                    // std::cout << "amr moving to point scan : " << task["target_point"] << std::endl;
                    // robot.navigation(task["target_point"].asString());

                    std::list<std::string> move_list = gen_path(amr_hardware_info["determine_point"].asString(),task["target_point"].asString());
                    if(move_list.empty())
                    {
                        amr_mission_response["mission_error_code"] = MISSION_ERROR_PATH;
                        break;
                    }
                    if(*move_list.begin() == amr_hardware_info["determine_point"].asString() && move_list.size() > 1)
                    {
                        move_list.pop_front();
                    }
                    robot.navigation(amr_hardware_info["determine_point"].asString(),move_list);


                    while (!checkTarget(task["target_point"].asString()) && amr_hardware_info["commodity"].asInt() != LIFT_LEVEL_1)
                    {
                        /* code */
                        if(amr_control_signal["cancel"].asBool())
                        {
                            robot.cancelNavigation();
                            break;
                        }
                        if(amr_control_signal["resume_manual"].asBool())
                        {
                            amr_mission_response["mission_state"] = MISSION_STATE_RUNNING;
                            robot.resumeNavigation();
                        }
                        if(amr_control_signal["pause_manual"].asBool())
                        {
                            amr_mission_response["mission_state"] = MISSION_STATE_SUSPEND;
                            robot.pauseNavigation();
                        }
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                    robot.pauseNavigation();
                    std::cout << " ------------------------------moved scan point\n";
                    if(amr_control_signal["cancel"].asBool())
                    {
                        break;
                    }
                }
                if(task["task_name"] == "navigation")
                {
                    std::cout << "amr moving to point : " << task["target_point"] << std::endl;
                    
                    std::list<std::string> move_list = gen_path(amr_hardware_info["determine_point"].asString(),task["target_point"].asString());

                    if(move_list.empty())
                    {
                        amr_mission_response["mission_error_code"] = MISSION_ERROR_PATH;
                        break;
                    }

                    if(*move_list.begin() == amr_hardware_info["determine_point"].asString() && move_list.size() > 1)
                    {
                        move_list.pop_front();
                    }
                    robot.navigation(amr_hardware_info["determine_point"].asString(),move_list);

                    while (!checkTarget(task["target_point"].asString()))
                    {
                        /* code */
                        if(amr_control_signal["cancel"].asBool())
                        {
                            robot.cancelNavigation();
                            break;
                        }
                        if(amr_control_signal["resume_manual"].asBool())
                        {
                            amr_mission_response["mission_state"] = MISSION_STATE_RUNNING;
                            robot.resumeNavigation();
                        }
                        if(amr_control_signal["pause_manual"].asBool())
                        {
                            amr_mission_response["mission_state"] = MISSION_STATE_SUSPEND;
                            robot.pauseNavigation();
                        }
                        std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    }
                    std::cout << " ------------------------------moved \n";
                    if(amr_control_signal["cancel"].asBool())
                    {
                        break;
                    }
                }
            }
            if(amr_control_signal["cancel"].asBool()) // mission is cancel
            {
                amr_control_signal["cancel"] = false;
                std::cout << "mission is canceled!\n";
                amr_mission_response["mission_state"] = MISSION_STATE_CANCEL;
            } else if(board_state[7] == 1)
            {
                std::cout << "mission is canceled because lift error!\n";
                amr_mission_response["mission_error_code"] = MISSION_ERROR_LIFT;
                amr_mission_response["mission_state"] = MISSION_STATE_CANCEL;
                clearErrorBoard();
            } else if(amr_mission_response["mission_error_code"].asInt() == MISSION_ERROR_QRCODE)
            {
                std::cout << "mission is canceled because scan qrcode error!\n";
                amr_mission_response["mission_state"] = MISSION_STATE_CANCEL;
            } else if(amr_mission_response["mission_error_code"].asInt() == MISSION_ERROR_PATH)
            {
                std::cout << "mission is canceled because can't generate path!\n";
                amr_mission_response["mission_state"] = MISSION_STATE_CANCEL;
            }
            else // mission is completed
            {
                amr_mission_response["mission_state"] = MISSION_STATE_COMPLETE;
            }
            amr_mission_response["action_index"] = -1;
            robot_state = ROBOT_STATE_IDLE;
            amr_mission_req["valid"] = false;
        }

        if(amr_relocation_signal["valid"].asBool())
        {
            std::cout << "amr excute relocation\n";
            robot.relocation(amr_relocation_signal["x"].asFloat(),amr_relocation_signal["y"].asFloat(),amr_relocation_signal["angle"].asFloat(),amr_relocation_signal["length"].asFloat());
            while(!robot.confirmCorrectLocation())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(2000));
            }
            amr_relocation_signal["valid"] = false;
        }

        if(amr_motion_signal["valid"].asBool())
        {
            std::cout << "amr excute motion\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(2000));
            amr_motion_signal["valid"] = false;
        }

        if(amr_control_signal["cancel"].asBool())
        {
            amr_control_signal["cancel"] = false;
        }

        if(amr_control_signal["pause"].asBool())
        {
            amr_control_signal["pause"] = false;
        }

        if(amr_control_signal["resume"].asBool())
        {
            amr_control_signal["resume"] = false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
}

void thread_update_amr_state_func()
{
    while (true)
    {
        /* code */
        AMR_State_Structure p;
        if(seer_state_json["blocked"].asBool() || seer_state_json["emergency"].asBool())
        {
            robot_state = ROBOT_STATE_ERROR;
        }
        else if(amr_mission_response["mission_state"] == MISSION_STATE_RUNNING)
        {
            robot_state = ROBOT_STATE_ACTIVE;
        }
        else if(amr_mission_response["mission_state"] == MISSION_STATE_SUSPEND)
        {
            robot_state = ROBOT_STATE_STOP;
        }
        else
        {
            robot_state = ROBOT_STATE_IDLE;
        }

        memset(p.seer_state,0,SEER_STATE_SIZE);
        {
            std::lock_guard<std::mutex> lock(mutex_seer_state);
            std::string SeerStr = "";
            Json::StreamWriterBuilder writer;
            writer["indentation"] = "";
            SeerStr = Json::writeString(writer, seer_state_json);
            memcpy(p.seer_state,SeerStr.data(),SeerStr.size());
            if(!seer_state_json["current_station"].asString().empty())
            {
                amr_hardware_info["determine_point"] = seer_state_json["current_station"];
            }
        }
        p.lift_state = (LIFT_LEVEL)amr_hardware_info["lift"].asInt();


        Json::Value di3 = seer_state_json["DI"][3];
        // std::cout << "id : " << di3["id"].asInt() << "\n";
        if(di3["valid"].asBool())
        {
            if(di3["status"].asBool()) 
            {
                amr_hardware_info["commodity"] = LIFT_LEVEL_1;
            }
            else
            {
                amr_hardware_info["commodity"] = LIFT_LEVEL_0;
            }
        }
        p.commodity_state = (COMMODITY_STATE)amr_hardware_info["commodity"].asInt();
        
        

        p.robot_state = robot_state;
        p.mission_response.action_index = amr_mission_response["action_index"].asInt();
        p.mission_response.mission_code = amr_mission_response["mission_code"].asInt();
        p.mission_response.mission_error_code = (MISSION_ERROR_CODE)amr_mission_response["mission_error_code"].asInt();
        p.mission_response.mission_state = (MISSION_STATE)amr_mission_response["mission_state"].asInt();

        // std::cout << "robot state : " << (int)robot_state << std::endl;
        int r = pthread_mutex_lock(&shm_amr_state->rw_mutex);
        if (r == EOWNERDEAD) 
        {
            std::cerr << "shm amr state EOWNERDEAD on rw_mutex, recovering...\n";
            pthread_mutex_consistent(&shm_amr_state->rw_mutex);
        } 
        else if (r != 0) 
        {
            errno = r; 
            perror("pthread_mutex_lock rw in loop");
            break;
        }
        // update state of amr for server.
        memcpy(shm_amr_state->data,&p,sizeof(AMR_State_Structure));

        if (pthread_mutex_unlock(&shm_amr_state->rw_mutex) != 0) 
        { 
            perror("pthread_mutex_unlock rw in loop"); 
            break; 
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

int main(int argc,char *argv[])
{
    amr_control_signal["cancel"] = false;
    amr_control_signal["resume_manual"] = false;
    amr_control_signal["pause_manual"] = false;

    amr_relocation_signal["x"] = 0;
    amr_relocation_signal["y"] = 0;
    amr_relocation_signal["angle"] = 0;
    amr_relocation_signal["length"] = 0;
    amr_relocation_signal["valid"] = false;

    amr_motion_signal["vx"] = 0;
    amr_motion_signal["vy"] = 0;
    amr_motion_signal["vangle"] = 0;
    amr_motion_signal["duration"] = 0;
    amr_motion_signal["false"] = false;

    amr_mission_req["valid"] = false;

    amr_mission_response["mission_code"] = -1;
    amr_mission_response["action_code"] = -1;

    amr_mission_response["mission_state"] = MISSION_STATE_NONE; 
    amr_mission_response["mission_error_code"] = MISSION_ERROR_NONE; 
    
    amr_hardware_info["commodity"] = COMMODITY_NONE;
    amr_hardware_info["lift"] = LIFT_NONE;
    amr_hardware_info["determine_point"] = "LM1";

    signal(SIGINT, terminal_sig_callback);
    signal(SIGTERM, terminal_sig_callback);
    
    setLedRGB(0);

    // command 
    // open/create
    shm_amr_command_fd = shm_open(SHM_AMR_COMMAND_NAME, O_CREAT | O_RDWR, 0666);
    if (shm_amr_command_fd < 0) 
    { 
        perror("shm_amr_command open"); 
        return 1; 
    }
    // ensure size
    if (ftruncate(shm_amr_command_fd, sizeof(SharedBlockAMRCommand)) != 0) 
    { 
        perror("ftruncate"); 
        close(shm_amr_command_fd); 
        return 1; 
    }
    shm_amr_command = (SharedBlockAMRCommand*)mmap(nullptr, sizeof(SharedBlockAMRCommand), PROT_READ | PROT_WRITE, MAP_SHARED, shm_amr_command_fd, 0);
    if (shm_amr_command == MAP_FAILED) 
    { 
        perror("mmap"); 
        close(shm_amr_command_fd); 
        return 1; 
    }
    bool need_amr_command_init = (shm_amr_command->magic != SHM_AMR_COMMAND_MAGIC);
    if (need_amr_command_init) 
    {
        // initialize memory
        memset(shm_amr_command, 0, sizeof(SharedBlockAMRCommand));

        // init mutex attributes    
        pthread_mutexattr_t mattr;
        if (pthread_mutexattr_init(&mattr) != 0) 
        { 
            perror("pthread_mutexattr_init"); 
            cleanup(); 
            return 1; 
        }
        if (pthread_mutexattr_setpshared(&mattr, PTHREAD_PROCESS_SHARED) != 0) 
        { 
            perror("setpshared"); 
            cleanup(); 
            return 1; 
        }
        if (pthread_mutexattr_setrobust(&mattr, PTHREAD_MUTEX_ROBUST) != 0) 
        { 
            perror("setrobust"); 
            cleanup(); 
            return 1; 
        }

        if (pthread_mutex_init(&shm_amr_command->rw_mutex, &mattr) != 0) 
        { 
            perror("pthread_mutex_init rw"); 
            cleanup(); 
            return 1; 
        }
        if (pthread_mutex_init(&shm_amr_command->rc_mutex, &mattr) != 0) 
        { 
            perror("pthread_mutex_init rc"); 
            cleanup(); 
            return 1; 
        }
        pthread_mutexattr_destroy(&mattr);

        shm_amr_command->version = 1;
        shm_amr_command->read_count = 0;
        shm_amr_command->len = 0;
        shm_amr_command->magic = SHM_AMR_COMMAND_MAGIC;

        std::cout << "created and initialized SHM AMR COMMAND (version=1)\n";
    }
    else
    {
        // attach: bump version while holding rw_mutex (handle EOWNERDEAD)
        int r = pthread_mutex_lock(&shm_amr_command->rw_mutex);
        if (r == EOWNERDEAD) {
            std::cerr << "shm amr command detected previous owner died while holding rw_mutex; making consistent\n";
            // Recovery: mark consistent
            pthread_mutex_consistent(&shm_amr_command->rw_mutex);
        } 
        else if (r != 0) 
        {
            errno = r; 
            perror("pthread_mutex_lock rw");
            cleanup(); 
            return 1;
        }
        // safe to bump version and reset len
        shm_amr_command->version = shm_amr_command->version + 1;
        shm_amr_command->len = 0;
        // if desired, reset other transient fields; keep read_count (should be 0)
        if (pthread_mutex_unlock(&shm_amr_command->rw_mutex) != 0) 
        { 
            perror("pthread_mutex_unlock rw"); 
            cleanup(); 
            return 1; 
        }
        std::cout << "shm amr command attached to existing SHM, bumped version = " << shm_amr_command->version << "\n";        
    }


    // state
    // open/create
    shm_amr_state_fd = shm_open(SHM_AMR_STATE_NAME, O_CREAT | O_RDWR, 0666);
    if (shm_amr_state_fd < 0) 
    { 
        perror("shm_amr_state open"); 
        return 1; 
    }
    // ensure size
    if (ftruncate(shm_amr_state_fd, sizeof(SharedBlockAMRState)) != 0) 
    { 
        perror("ftruncate"); 
        close(shm_amr_state_fd); 
        return 1; 
    }
    shm_amr_state = (SharedBlockAMRState*)mmap(nullptr, sizeof(SharedBlockAMRState), PROT_READ | PROT_WRITE, MAP_SHARED, shm_amr_state_fd, 0);
    if (shm_amr_state == MAP_FAILED) 
    { 
        perror("mmap"); 
        close(shm_amr_state_fd); 
        return 1; 
    }
    bool need_amr_state_init = (shm_amr_state->magic != SHM_AMR_STATE_MAGIC);
    if (need_amr_state_init) 
    {
        // initialize memory
        memset(shm_amr_state, 0, sizeof(SharedBlockAMRState));
        // init mutex attributes    
        pthread_mutexattr_t mattr;
        if (pthread_mutexattr_init(&mattr) != 0) 
        { 
            perror("pthread_mutexattr_init"); 
            cleanup(); 
            return 1; 
        }
        if (pthread_mutexattr_setpshared(&mattr, PTHREAD_PROCESS_SHARED) != 0) 
        { 
            perror("setpshared"); 
            cleanup(); 
            return 1; 
        }
        if (pthread_mutexattr_setrobust(&mattr, PTHREAD_MUTEX_ROBUST) != 0) 
        { 
            perror("setrobust"); 
            cleanup(); 
            return 1; 
        }

        if (pthread_mutex_init(&shm_amr_state->rw_mutex, &mattr) != 0) 
        { 
            perror("pthread_mutex_init rw"); 
            cleanup(); 
            return 1; 
        }
        if (pthread_mutex_init(&shm_amr_state->rc_mutex, &mattr) != 0) 
        { 
            perror("pthread_mutex_init rc"); 
            cleanup(); 
            return 1; 
        }
        pthread_mutexattr_destroy(&mattr);
        shm_amr_state->version = 1;
        shm_amr_state->read_count = 0;
        shm_amr_state->len = 0;
        shm_amr_state->magic = SHM_AMR_STATE_MAGIC;
        std::cout << "created and initialized SHM AMR STATE (version=1)\n";
    }
    else
    {
        // attach: bump version while holding rw_mutex (handle EOWNERDEAD)
        int r = pthread_mutex_lock(&shm_amr_state->rw_mutex);
        if (r == EOWNERDEAD) {
            std::cerr << "detected previous owner died while holding rw_mutex; making consistent\n";
            // Recovery: mark consistent
            pthread_mutex_consistent(&shm_amr_state->rw_mutex);
        } 
        else if (r != 0) 
        {
            errno = r; 
            perror("pthread_mutex_lock rw");
            cleanup(); 
            return 1;
        }
        // safe to bump version and reset len
        shm_amr_state->version = shm_amr_state->version + 1;
        shm_amr_state->len = 0;
        // if desired, reset other transient fields; keep read_count (should be 0)
        if (pthread_mutex_unlock(&shm_amr_state->rw_mutex) != 0) 
        { 
            perror("pthread_mutex_unlock rw"); 
            cleanup(); 
            return 1; 
        }
        std::cout << "attached to existing SHM, bumped version = " << shm_amr_state->version << "\n";        
    }
    //

    robot.addStatusKey("current_station");
    robot.addStatusKey("x");
    robot.addStatusKey("y");
    robot.addStatusKey("angle");
    robot.addStatusKey("confidence");
    robot.addStatusKey("last_station");
    robot.addStatusKey("blocked");
    robot.addStatusKey("block_reason");
    robot.addStatusKey("area_ids");
    robot.addStatusKey("vx");
    robot.addStatusKey("vy");
    robot.addStatusKey("battery_level");
    robot.addStatusKey("task_status");
    robot.addStatusKey("target_id");
    robot.addStatusKey("emergency");
    robot.addStatusKey("unfinished_path");
    robot.addStatusKey("target_dist");
    robot.addStatusKey("reloc_status");
    robot.addStatusKey("current_map");
    robot.addStatusKey("charging");
    robot.addStatusKey("errors");
    robot.addStatusKey("voltage");
    robot.addStatusKey("DI");
    robot.startCommunication();
    robot.confirmCorrectLocation();

    std::thread thread_read_write_amr_command(thread_read_write_amr_command_func);
    thread_read_write_amr_command.detach();

    std::thread thread_update_state_amr(thread_update_amr_state_func);
    thread_update_state_amr.detach();

    std::thread thread_excute_command(thread_excute_command_func);
    thread_excute_command.detach();

    robot_state = ROBOT_STATE_IDLE;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    uint8_t led_cur = 0;
    setLedRGB(10);
    led_cur = 10;
    while (running)
    {
        /* code */
        readStateBoard();
        robot.requestAllStatusSrc();
        {
            std::lock_guard<std::mutex> lock(mutex_seer_state);
            seer_state_json = robot.getAllStatusSrc();
        }
        // std::cout << robot_state << "\n";
        if(amr_mission_response["mission_error_code"].asInt() != MISSION_ERROR_NONE)
        {
            if(led_cur != 8)
            {
                setLedRGB(8);
                led_cur = 8;
            }
        }
        else
        {
            switch(robot_state)
            {
                case ROBOT_STATE_ERROR:
                {
                    if(led_cur != 8)
                    {
                        setLedRGB(8);
                        led_cur = 8;
                    }
                    break;
                }
                case ROBOT_STATE_IDLE:
                {
                    if(led_cur != 10)
                    {
                        setLedRGB(10);
                        led_cur = 10;
                    }
                    break;
                }
                case ROBOT_STATE_ACTIVE:
                case ROBOT_STATE_STOP:
                {
                    if(led_cur != 2)
                    {
                        setLedRGB(2);
                        led_cur = 2;
                    }
                    break;
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    cleanup();
    return 0;
}
