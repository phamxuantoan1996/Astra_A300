#include "common.h"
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

#include <jsoncpp/json/json.h>
#include <sstream>
#include <httplib.h>

SharedBlockAMRCommand* shm_amr_command = nullptr;
int shm_amr_command_fd = -1;
SharedBlockAMRState* shm_amr_state = nullptr;
int shm_amr_state_fd = -1;

Json::Value amr_control_signal;
Json::Value amr_mission_req;
Json::Value amr_relocation_signal;
Json::Value amr_motion_signal;
Json::Value amr_mission_response;
Json::Value amr_hardware_info;
Json::Value amr_seer_state;
ROBOT_STATE robot_state;


std::atomic<bool> running{true};
httplib::Server http_server;
std::mutex mutex_cout;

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

bool wait_and_attach_amr_command() 
{
    while (running) 
    {
        shm_amr_command_fd = shm_open(SHM_AMR_COMMAND_NAME, O_RDWR, 0666);
        if (shm_amr_command_fd < 0) 
        {
            std::cerr << "waiting for SHM (writer)...\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            continue;
        }

        // check size
        struct stat st;
        if (fstat(shm_amr_command_fd, &st) != 0) 
        { 
            perror("fstat"); 
            close(shm_amr_command_fd); 
            shm_amr_command_fd = -1;
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            continue;
        }

        if (st.st_size < sizeof(SharedBlockAMRCommand)) 
        {
            std::cerr << "SHM exists but not sized yet, wait...\n";
            close(shm_amr_command_fd);
            shm_amr_command_fd = -1;
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            continue;
        }

        shm_amr_command = (SharedBlockAMRCommand*)mmap(nullptr, sizeof(SharedBlockAMRCommand),
                                                        PROT_READ | PROT_WRITE, MAP_SHARED, shm_amr_command_fd, 0);
        if (shm_amr_command == MAP_FAILED) 
        { 
            perror("mmap"); 
            close(shm_amr_command_fd); 
            shm_amr_command_fd = -1;
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            continue;
        }

        // wait until writer sets magic
        while (running && shm_amr_command->magic != SHM_AMR_COMMAND_MAGIC) 
        {
            std::cerr << "SHM present but not initialized. waiting...\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }

        std::cout << "attached shm amr command(version=" << shm_amr_command->version << ")\n";
        return true;
    }
    return false;
}

bool wait_and_attach_amr_state() 
{
    while (running) 
    {
        shm_amr_state_fd = shm_open(SHM_AMR_STATE_NAME, O_RDWR, 0666);
        if (shm_amr_state_fd < 0) 
        {
            std::cerr << "waiting for SHM (writer)...\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            continue;
        }
        // check size
        struct stat st;
        if (fstat(shm_amr_state_fd, &st) != 0) 
        { 
            perror("fstat"); 
            close(shm_amr_state_fd); 
            shm_amr_state_fd = -1;
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            continue;
        }

        if (st.st_size < sizeof(SharedBlockAMRState)) 
        {
            std::cerr << "SHM exists but not sized yet, wait...\n";
            close(shm_amr_state_fd);
            shm_amr_state_fd = -1;
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            continue;
        }

        shm_amr_state = (SharedBlockAMRState*)mmap(nullptr, sizeof(SharedBlockAMRState),
                                                        PROT_READ | PROT_WRITE, MAP_SHARED, shm_amr_state_fd, 0);
        if (shm_amr_state == MAP_FAILED) 
        { 
            perror("mmap"); 
            close(shm_amr_state_fd); 
            shm_amr_state_fd = -1;
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            continue;
        }

        // wait until writer sets magic
        while (running && shm_amr_state->magic != SHM_AMR_STATE_MAGIC) 
        {
            std::cerr << "SHM present but not initialized. waiting...\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }

        std::cout << "attached shm amr state(version=" << shm_amr_state->version << ")\n";
        return true;
    }
    return false;
}

void http_server_init()
{
    /* init http server */
    // POST /work_mode  --> receive JSON, return JSON
    http_server.Post("/work_mode", [](const httplib::Request& req, httplib::Response& res) {
        std::istringstream ss(req.body);
        Json::CharReaderBuilder rbuilder;
        Json::Value root;
        std::string errs;

        if (!Json::parseFromStream(rbuilder, ss, &root, &errs)) {
            res.status = 400;
            res.set_content("{\"error\":\"Invalid JSON\"}", "application/json");
            return;
        }
        
        if (!root.isMember("work_mode") || !root["work_mode"].isBool()) {
            res.status = 400;
            res.set_content("{\"error\":\"missing or invalid key: work_mode\"}", "application/json");
            return;
        }

        amr_control_signal["work_mode"] = root["work_mode"].asBool();

        Json::Value reply;
        reply["response"] = 0;
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

    // POST /cancel  --> receive JSON, return JSON
    http_server.Post("/cancel", [](const httplib::Request& req, httplib::Response& res) {
        std::istringstream ss(req.body);
        Json::CharReaderBuilder rbuilder;
        Json::Value root;
        std::string errs;

        if (!Json::parseFromStream(rbuilder, ss, &root, &errs)) {
            res.status = 400;
            res.set_content("{\"error\":\"Invalid JSON\"}", "application/json");
            return;
        }
        
        if (!root.isMember("cancel") || !root["cancel"].isBool()) {
            res.status = 400;
            res.set_content("{\"error\":\"missing or invalid key: cancel\"}", "application/json");
            return;
        }

        amr_control_signal["cancel"] = true;

        Json::Value reply;
        reply["response"] = 0;
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

    // POST /resume  --> receive JSON, return JSON
    http_server.Post("/resume", [](const httplib::Request& req, httplib::Response& res) {
        std::istringstream ss(req.body);
        Json::CharReaderBuilder rbuilder;
        Json::Value root;
        std::string errs;

        if (!Json::parseFromStream(rbuilder, ss, &root, &errs)) {
            res.status = 400;
            res.set_content("{\"error\":\"Invalid JSON\"}", "application/json");
            return;
        }
        
        if (!root.isMember("resume") || !root["resume"].isBool()) {
            res.status = 400;
            res.set_content("{\"error\":\"missing or invalid key: resume\"}", "application/json");
            return;
        }

        amr_control_signal["resume"] = true;

        Json::Value reply;
        reply["response"] = 0;
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

    // POST /pause  --> receive JSON, return JSON
    http_server.Post("/pause", [](const httplib::Request& req, httplib::Response& res) {
        std::istringstream ss(req.body);
        Json::CharReaderBuilder rbuilder;
        Json::Value root;
        std::string errs;

        if (!Json::parseFromStream(rbuilder, ss, &root, &errs)) {
            res.status = 400;
            res.set_content("{\"error\":\"Invalid JSON\"}", "application/json");
            return;
        }
        
        if (!root.isMember("pause") || !root["pause"].isBool()) {
            res.status = 400;
            res.set_content("{\"error\":\"missing or invalid key: pause\"}", "application/json");
            return;
        }
        amr_control_signal["pause"] = true;
        Json::Value reply;
        reply["response"] = 0;
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

    // POST /lift  --> receive JSON, return JSON
    http_server.Post("/lift", [](const httplib::Request& req, httplib::Response& res) {
        std::istringstream ss(req.body);
        Json::CharReaderBuilder rbuilder;
        Json::Value root;
        std::string errs;

        if (!Json::parseFromStream(rbuilder, ss, &root, &errs)) {
            res.status = 400;
            res.set_content("{\"error\":\"Invalid JSON\"}", "application/json");
            return;
        }
        
        if (!root.isMember("lift") || !root["lift"].isBool()) {
            res.status = 400;
            res.set_content("{\"error\":\"missing or invalid key: lift\"}", "application/json");
            return;
        }

        if(root["lift"].asBool())
        {
            amr_control_signal["lift"] = LIFT_LEVEL_1;
        }
        else
        {
            amr_control_signal["lift"] = LIFT_LEVEL_0;
        }
        Json::Value reply;
        reply["response"] = 0;
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

    http_server.Post("/relocation", [](const httplib::Request& req, httplib::Response& res) {
        std::istringstream ss(req.body);
        Json::CharReaderBuilder rbuilder;
        Json::Value root;
        std::string errs;

        if (!Json::parseFromStream(rbuilder, ss, &root, &errs)) {
            res.status = 400;
            res.set_content("{\"error\":\"Invalid JSON\"}", "application/json");
            return;
        }
        
        if (!root.isMember("x") || !root["x"].isDouble() || !root.isMember("y") || !root["y"].isDouble() 
            || !root.isMember("angle") || !root["angle"].isDouble() || !root.isMember("length") 
            || !root["length"].isDouble() || robot_state != ROBOT_STATE_IDLE 
            || amr_relocation_signal["valid"].asBool()) 
        {
            res.status = 400;
            res.set_content("{\"error\":\"missing or invalid key\"}", "application/json");
            return;
        }
        //
        amr_relocation_signal["valid"] = true;
        amr_relocation_signal["x"] = root["x"].asFloat();
        amr_relocation_signal["y"] = root["y"].asFloat();
        amr_relocation_signal["angle"] = root["angle"].asFloat();
        amr_relocation_signal["length"] = root["length"].asFloat();
        //
        Json::Value reply;
        reply["response"] = 0;
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

    // POST /dispatch  --> receive JSON, return JSON
    http_server.Post("/dispatch", [](const httplib::Request& req, httplib::Response& res) {
        std::istringstream ss(req.body);
        Json::CharReaderBuilder rbuilder;
        Json::Value root;
        std::string errs;
        if (!Json::parseFromStream(rbuilder, ss, &root, &errs)) {
            res.status = 400;
            res.set_content("{\"error\":\"Invalid JSON\"}", "application/json");
            return;
        }

        bool check_mission = false;
        if(root["mission_type"].isBool() && root["mission_code"].isInt() && root["mission_details"].isArray())
        {
            bool check_action = true;
            for(const auto &item : root["mission_details"])
            {
                if (item["action_name"].isString())
                {
                    /* code */
                    if(item["action_name"].asString() == "pick" || item["action_name"].asString() == "put" || item["action_name"].asString() == "navigation")
                    {
                        if(item["action_name"].asString() == "pick")
                        {
                            if(item["qr_code"].isInt() && item["point_out1"].isString() && item["point_in"].isString() && item["point_out2"].isString())
                            {
                                std::cout << "--------ok pick\n";
                                continue;
                            }
                            else
                            {
                                std::cout << "--------error pick\n";
                            }
                        }
                        else if(item["action_name"].asString() == "put")
                        {
                            
                            if(item["point_out1"].isString() && item["point_in"].isString() && item["point_out2"].isString())
                            {
                                std::cout << "-------ok put\n";
                                continue;
                            }
                            else
                            {
                                std::cout << "-------error put\n";
                            }
                        }
                        else if(item["action_name"].asString() == "navigation")
                        {
                            if(item["target_point"].isString())
                            {
                                continue;
                            }
                            else
                            {
                                std::cout << "--------error nav\n";
                            }
                        }
                    }
                }
                std::cout << "--------error " << item["action_name"].asString() << "\n";
                check_action = false;
            }
            if(check_action)
            {
                
                check_mission = true;
            }
        }

        if(!check_mission)
        {
            res.status = 400;
            res.set_content("{\"error\":\"missing or invalid key\"}", "application/json");
            return;
        }
        std::cout << "robot state : " << (int)robot_state << std::endl;
        Json::Value reply;
        if(robot_state == ROBOT_STATE_IDLE && !amr_mission_req["valid"].asBool() && root["mission_type"].asBool() == amr_control_signal["work_mode"].asBool() && amr_hardware_info["lift"].asInt() == LIFT_LEVEL_0)
        {
            amr_mission_req["mission"] = req.body;
            amr_mission_req["valid"] = true;
            reply["response"] = 0;
        }
        else
        {
            reply["response"] = 1;
        }
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

    http_server.Get("/status", [](const httplib::Request& req, httplib::Response& res) {
        Json::Value root;

        if(amr_seer_state["valid"].asBool())
        {
            root["seer"] = amr_seer_state["state"];
        }
        else
        {
            root["seer"] = Json::nullValue;
        }

        root["mission"] = amr_mission_response;
        root["lift"] = amr_hardware_info["lift"];
        root["commodity"] = amr_hardware_info["commodity"];
        root["robot_state"] = robot_state;


        Json::StreamWriterBuilder writer;
        res.set_content(Json::writeString(writer, root), "application/json");
    });
}

void thread_send_command_amr_func()
{
    while (true)
    {
        /* code */
        int r = pthread_mutex_lock(&shm_amr_command->rw_mutex);
        if (r == EOWNERDEAD) 
        {
            std::cerr << "[Writer] EOWNERDEAD on rw_mutex, recovering...\n";
            pthread_mutex_consistent(&shm_amr_command->rw_mutex);
        } 
        else if (r != 0) 
        {
            errno = r; 
            perror("pthread_mutex_lock rw in loop");
            break;
        }

        AMR_Command_Structure *p = (AMR_Command_Structure*)shm_amr_command->data;

        if (amr_control_signal["cancel"].asBool())
        {
            /* code */
            p->amr_signal.signal_cancel = true;
            amr_control_signal["cancel"] = false;
        }
        if (amr_control_signal["pause"].asBool())
        {
            /* code */
            p->amr_signal.signal_pause_manual = true;
            amr_control_signal["pause"] = false;
        }
        if (amr_control_signal["resume"].asBool())
        {
            /* code */
            p->amr_signal.signal_resume_manual = true;
            amr_control_signal["resume"] = false;
        }
        if (amr_mission_req["valid"].asBool() && !p->amr_mission.valid)
        {
            std::cout << "send mission\n";
            memcpy(p->amr_mission.mission_req,amr_mission_req["mission"].asString().data(),MISSION_REQ_SIZE);
            p->amr_mission.valid = true;
        }
        if(p->amr_mission.confirm_mission)
        {
            amr_mission_req["valid"] = false;
            p->amr_mission.valid = false;
            p->amr_mission.confirm_mission = false;
        }
        if(!p->amr_signal.signal_relocation.valid && amr_relocation_signal["valid"].asBool())
        {
            std::cout << "send relcation\n";
            p->amr_signal.signal_relocation.x = amr_relocation_signal["x"].asFloat();
            p->amr_signal.signal_relocation.y = amr_relocation_signal["y"].asFloat();
            p->amr_signal.signal_relocation.angle = amr_relocation_signal["angle"].asFloat();
            p->amr_signal.signal_relocation.length = amr_relocation_signal["length"].asFloat();
            p->amr_signal.signal_relocation.valid = true;
            amr_relocation_signal["valid"] = false;
        }
        if (pthread_mutex_unlock(&shm_amr_command->rw_mutex) != 0) 
        { 
            perror("pthread_mutex_unlock rw in loop"); 
            break; 
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void thread_read_state_amr_func()
{
    while (true)
    {
        /* code */
        // acquire rc_mutex
        int r;

        {
            std::lock_guard<std::mutex> lock(mutex_cout);
            // std::cout << "read state\n";
        }
        // std::cout << "lock rw_mutex\n";
        r = pthread_mutex_lock(&shm_amr_state->rw_mutex);
        if (r == EOWNERDEAD) 
        {
            std::cerr << "shm amr state EOWNERDEAD on rw_mutex, recovering...\n";
            pthread_mutex_consistent(&shm_amr_state->rw_mutex); 
        }
    
        AMR_State_Structure p;
        memcpy(&p,shm_amr_state->data,sizeof(AMR_State_Structure));
        
        pthread_mutex_unlock(&shm_amr_state->rw_mutex);
        // std::cout << "unlock rw_mutex\n";
        //
        Json::Value root;
        Json::CharReaderBuilder reader;
        std::string errs;
        std::istringstream ss(std::string(p.seer_state));
        bool ok = Json::parseFromStream(reader, ss, &root, &errs);
        if (!ok) {
            std::cerr << "Parse error: " << errs << std::endl;
        }
        else
        {
            amr_seer_state["valid"] = true;
            amr_seer_state["state"] = root;
        }

        robot_state = p.robot_state;
        amr_hardware_info["lift"] = p.lift_state;
        amr_hardware_info["commodity"] = p.commodity_state;

        amr_mission_response["mission_code"] = p.mission_response.mission_code;
        amr_mission_response["action_index"] = p.mission_response.action_index;
        amr_mission_response["mission_state"] = p.mission_response.mission_state;
        amr_mission_response["mission_error_code"] = p.mission_response.mission_error_code;
        //
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

int main(int argc,char *argv[])
{
    amr_seer_state["valid"] = false;

    amr_control_signal["cancel"] = false;
    amr_control_signal["resume"] = false;
    amr_control_signal["pause"] = false;
    amr_control_signal["work_mode"] = false;
    amr_control_signal["lift"] = LIFT_NONE;

    amr_relocation_signal["valid"] = false;

    amr_motion_signal["valid"] = false;

    amr_mission_req["valid"] = false;

    amr_mission_response["action_index"] = -1;
    amr_mission_response["mission_code"] = -1;
    amr_mission_response["mission_state"] = MISSION_STATE_NONE;
    amr_mission_response["mission_error_code"] = MISSION_ERROR_NONE;

    amr_hardware_info["lift"] = LIFT_NONE;
    amr_hardware_info["commodity"] = COMMODITY_NONE;

    robot_state = ROBOT_STATE_NONE;

    signal(SIGINT, terminal_sig_callback);
    signal(SIGTERM, terminal_sig_callback);

    if (!wait_and_attach_amr_command()) 
    {
        return 1;
    }

    if (!wait_and_attach_amr_state())
    {
        /* code */
        return 1;
    }
    

    http_server_init();

    http_server.new_task_queue = [] { return new httplib::ThreadPool(8); };
    std::thread http_server_thread([&]() {
        std::cout << "HTTP server starting on port 9000...\n";
        http_server.listen("0.0.0.0", 9000);  // BLOCKING
        std::cout << "HTTP server stopped.\n";
    });

    std::thread thread_read_state_amr(thread_read_state_amr_func);
    thread_read_state_amr.detach();

    std::thread thread_send_command_amr(thread_send_command_amr_func);
    thread_send_command_amr.detach();

    while (running)
    {
        /* code */
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    
    http_server.stop(); 
    http_server_thread.join(); 
    cleanup();
    return 0;
}