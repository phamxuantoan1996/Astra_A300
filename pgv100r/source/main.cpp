#include <iostream>

#include <pgv100r.h>
#include <thread>
#include <chrono>

#include <string>
#include <cstring>
#include <unistd.h>
#include <sstream>
#include <jsoncpp/json/json.h>

#include <httplib.h>

using namespace std;

std::atomic<bool> running{true};
httplib::Server http_server;

void terminal_sig_callback(int) 
{ 
    running = false; 

}

pgv100r module_pgv("/dev/CH340",BAUDRATE_115200);
int capture = 0;

void thread_read_datamatrix_func(void)
{
    while (true)
    {
        /* code */
        if(!module_pgv.connectToPVG())
        {
            this_thread::sleep_for(chrono::seconds(3));
            continue;
        }
        while (true)
        {
            /* code */
            if(capture > 0)
            {
                if(!module_pgv.readDataMatrix())
                    break;
                capture--;
            }

            this_thread::sleep_for(chrono::milliseconds(100));
        }
        module_pgv.disconnectPGV();
        this_thread::sleep_for(chrono::seconds(3));
    }
}

void http_server_init()
{
    /* init http server */
    // POST /work_mode  --> receive JSON, return JSON
    http_server.Post("/data_matrix", [](const httplib::Request& req, httplib::Response& res) {
        std::istringstream ss(req.body);
        Json::CharReaderBuilder rbuilder;
        Json::Value root;
        std::string errs;

        if (!Json::parseFromStream(rbuilder, ss, &root, &errs)) {
            res.status = 400;
            res.set_content("{\"error\":\"Invalid JSON\"}", "application/json");
            return;
        }
        
        if (!root.isMember("capture") || !root["capture"].isBool()) {
            res.status = 400;
            res.set_content("{\"error\":\"missing or invalid key: work_mode\"}", "application/json");
            return;
        }

        if (root["capture"].asBool())
        {
            /* code */
            capture = 1;
        }
        
        Json::Value reply;
        reply["response"] = true;
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

    http_server.Get("/data_matrix", [](const httplib::Request& req, httplib::Response& res) {
        Json::Value reply;
        reply["valid"] = module_pgv.getIsValid();
        reply["value"] = module_pgv.getDataMatrix();
        module_pgv.clearValid();
        Json::StreamWriterBuilder writer;
        res.status = 200;
        res.set_content(Json::writeString(writer, reply), "application/json");
    });

}

int main(int argc,char *argv[])
{
    signal(SIGINT, terminal_sig_callback);
    signal(SIGTERM, terminal_sig_callback);

    thread thread_read_datamatrix(thread_read_datamatrix_func);
    thread_read_datamatrix.detach();

    http_server_init();

    http_server.new_task_queue = [] { return new httplib::ThreadPool(8); };
    std::thread http_server_thread([&]() {
        std::cout << "HTTP server starting on port 9002...\n";
        http_server.listen("0.0.0.0", 9002);  // BLOCKING
        std::cout << "HTTP server stopped.\n";
    });

    while (running)
    {
        /* code */
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }


    http_server.stop(); 
    http_server_thread.join(); 
    return 0;
}