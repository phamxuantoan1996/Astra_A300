#include <iostream>
#include <Board_Extension_Modbus.h>
#include "httplib.h"
#include <jsoncpp/json/json.h>
using namespace std;

std::atomic<bool> running{true};
httplib::Server http_server;
Board_Extension_RTU board("/dev/CP2102",115200,'N',8,1);

void http_server_init()
{
    http_server.Get("/input_register", [](const httplib::Request& req, httplib::Response& res) {
        Json::Value reply;
        uint16_t *p_reg = nullptr;
        board.readInputRegs(1,0,10,&p_reg);
        if(p_reg != nullptr)
        {
            reply["valid"] = true;
            Json::Value reg_value(Json::arrayValue);
            for(uint8_t i = 0; i < 10; i++)
            {
                reg_value.append(p_reg[i]);
            }
            reply["value"] = reg_value;
            delete[] p_reg;
        }
        else
        {
            reply["valid"] = false;
        }

        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });
    http_server.Post("/holding_register", [](const httplib::Request& req, httplib::Response& res) {
        std::istringstream ss(req.body);
        Json::CharReaderBuilder rbuilder;
        Json::Value root;
        std::string errs;

        if (!Json::parseFromStream(rbuilder, ss, &root, &errs)) {
            res.status = 400;
            res.set_content("{\"error\":\"Invalid JSON\"}", "application/json");
            return;
        }
        
        if (!root["start_address"].isInt() || !root["num_of_reg"].isInt() || !root["value"].isArray()) 
        {
            res.status = 400;
            res.set_content("{\"error\":\"missing or invalid key: work_mode\"}", "application/json");
            return;
        }
        
        Json::Value value = root["value"];
        uint16_t *buffer = new uint16_t[root["num_of_reg"].asInt()];
        for(uint8_t i = 0; i < root["num_of_reg"].asInt(); i++)
        {
            buffer[i] = value[i].asInt();
        }

        bool response = board.writeHoldingReg(1,root["start_address"].asInt(),root["num_of_reg"].asInt(),buffer);
        delete[] buffer;

        Json::Value reply;
        reply["response"] = response;
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

}

void terminal_sig_callback(int) 
{ 
    running = false; 

}

int main(int argc,char *argv[])
{
    signal(SIGINT, terminal_sig_callback);
    signal(SIGTERM, terminal_sig_callback);

    board.startPoll();
    board.addInputRegsToPoll(1,0,10);
    
    http_server_init();

    http_server.new_task_queue = [] { return new httplib::ThreadPool(2); };
    std::thread http_server_thread([&]() {
        std::cout << "HTTP server starting on port 9001...\n";
        http_server.listen("0.0.0.0", 9001);  // BLOCKING
        std::cout << "HTTP server stopped.\n";
    });
    
    while (running)
    {
        /* code */
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    http_server.stop(); 
    http_server_thread.join(); 
    return 0;
}