#include "common.h"
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <signal.h>
#include <cstring>
#include <iostream>
#include <thread>
#include <chrono>
#include <mutex>
#include <atomic>
#include <cerrno>

#include <list>
#include <jsoncpp/json/json.h>
#include <sstream>
#include <sys/stat.h>

#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#define BUFFER_TRANSFER_SIZE 1024
#define NUMBER_OF_CALL 5
#define PORT_SERVER 9003
#define IP_SERVER "192.168.0.34"

SharedBlockAMRState* shm_amr_state = nullptr;
int shm_amr_state_fd = -1;
std::list<int> area_ids;
std::mutex mutex_area_ids;
std::mutex mutex_cout;
std::list<std::string> client_list;



std::atomic<bool> running{true};

void terminal_sig_callback(int) 
{ 
    running = false; 

}

void cleanup() 
{
    if (shm_amr_state && shm_amr_state != MAP_FAILED) 
        munmap(shm_amr_state, sizeof(SharedBlockAMRState));
    if (shm_amr_state_fd >= 0) 
        close(shm_amr_state_fd);
    std::cout << "cleanup done (shm kept)\n";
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

bool checkClient(std::string ip_address)
{
    for(std::string ip : client_list)
    {
        if (ip == ip_address)
        {
            /* code */
            return false;
        }
        
    }
    return true;
}

void thread_read_state_amr_func()
{
    while (true)
    {
        /* code */
        // acquire rw_mutex
        int r;
        {
            std::lock_guard<std::mutex> lock(mutex_cout);
            std::cout << "read state\n";
        }
        std::cout << "lock rw_mutex\n";
        r = pthread_mutex_lock(&shm_amr_state->rw_mutex);
        if (r == EOWNERDEAD) 
        {
            std::cerr << "shm amr state EOWNERDEAD on rw_mutex, recovering...\n";
            pthread_mutex_consistent(&shm_amr_state->rw_mutex); 
        }
        
        AMR_State_Structure p;
        memcpy(&p,shm_amr_state->data,sizeof(AMR_State_Structure));

        pthread_mutex_unlock(&shm_amr_state->rw_mutex);
        std::cout << "unlock rw_mutex\n";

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
            //get amr area
            std::lock_guard<std::mutex> lock(mutex_area_ids);
            if(root["area_ids"].isArray())
            {
                if(root["area_ids"].size() > 0)
                {
                    area_ids.clear();
                    for (uint8_t i = 0; i < root["area_ids"].size(); i++) 
                    {
                        int value = root["area_ids"][i].asInt();
                        // std::cout << value << " ";
                        area_ids.push_back(value);
                    }
                    // std::cout << "\n";
                }
                else
                {
                    area_ids.clear();
                }
            }

        }        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void thread_manage_client_func(int fd,std::string ip_address)
{
    char buffer[BUFFER_TRANSFER_SIZE];
    ssize_t bytes_read;

    // --- Set 5-second recv timeout ---
    struct timeval tv;
    tv.tv_sec = 60;   // 20 seconds
    tv.tv_usec = 0;
    if (setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
        perror("setsockopt failed");
        // clear ip_addr of client from list
        client_list.remove(ip_address);
        close(fd);
        return;
    }
    if (setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv)) < 0) {
        perror("setsockopt send timeout failed");
        // clear ip_addr of client from list
        client_list.remove(ip_address);
        close(fd);
        return;
    }

    while (1)
    {
        /* code */
        bytes_read = recv(fd, buffer, sizeof(buffer) - 1, 0);
        if (bytes_read > 0) 
        {
            buffer[bytes_read] = '\0';
            {
                std::lock_guard<std::mutex> lock(mutex_cout);
                std::cout << ip_address << " : " << std::string(buffer) << std::endl;
            }
            // Analysis json data
            // Prepare reader and JSON value
            Json::CharReaderBuilder readerBuilder;
            Json::Value root_recv;
            std::string errs;
            std::istringstream s(buffer);

            if (!Json::parseFromStream(readerBuilder, s, &root_recv, &errs)) 
            {
                std::cerr << "Failed to parse JSON: " << errs << std::endl;
                continue;
            }
            
            // Echo message back
            ssize_t total_sent = 0;
            ssize_t len = strlen(buffer);
            ssize_t bytes_send = 0;

            Json::Value root_send;
            Json::Value area_ids(Json::arrayValue);

            area_ids.append(1);
            area_ids.append(2);
            area_ids.append(3);

            root_send["area_ids"] = area_ids;

            Json::StreamWriterBuilder writer;
            writer["indentation"] = "  ";
            bytes_send = send(fd, Json::writeString(writer, root_send).c_str(), strlen(Json::writeString(writer, root_send).c_str()), MSG_NOSIGNAL);
            
            if (bytes_send < 0)
            {
                /* code */
                if (errno == EWOULDBLOCK || errno == EAGAIN) 
                {
                    std::cout << "send() timeout: client not receiving data." << std::endl;
                } 
                else if (errno == EPIPE || errno == ECONNRESET) 
                {
                    std::cout << "Client disconnected while sending." << std::endl;
                } 
                else 
                {
                    perror("send failed");
                }
                break;
            }

        }
        else if (bytes_read == 0) 
        {
            std::cout << "Client disconnected " <<  ip_address << std::endl;
            break;
        }
        else 
        { // recv returned -1
            if (errno == EAGAIN || errno == EWOULDBLOCK) 
            {
                std::cout << "Timeout: no data from client " << ip_address << " within 5 seconds" << std::endl;
                break; // disconnect after timeout
            } else {
                perror("recv failed");
                break;
            }
        }

    }
    close(fd);
    client_list.remove(ip_address);
    // clear ip_address of client from list
}

int main(int argc,char *argv[])
{
    int server_fd;
    struct sockaddr_in server_addr;

    int client_fd;
    struct sockaddr_in client_addr;
    socklen_t client_len = sizeof(client_addr);

    signal(SIGINT, terminal_sig_callback);
    signal(SIGTERM, terminal_sig_callback);

    if (!wait_and_attach_amr_state())
    {
        /* code */
        return 1;
    }

    struct Client_Info_Structure *client_info;

    signal(SIGPIPE, SIG_IGN);

    // create a socket
    server_fd = socket(AF_INET,SOCK_STREAM,0);
    if(server_fd < 0)
    {
        perror("creating socket");
        exit(EXIT_FAILURE);
    }

    // reuse address
    int opt = 1;
    if (setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0) 
    {
        perror("setsockopt");
        close(server_fd);
        exit(EXIT_FAILURE);
    }

    // bind
    memset(&server_addr,0,sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(PORT_SERVER);

    if (bind(server_fd,(struct sockaddr*)&server_addr,sizeof(server_addr)) < 0)
    {
        /* code */
        perror("bind");
        close(server_fd);
        exit(EXIT_FAILURE);
    }
    
    // listen
    std::cout << "Server is listening on port " << PORT_SERVER << " ................... \n";
    if (listen(server_fd,5) < 0)
    {
        /* code */
        perror("listen");
        close(server_fd);
        exit(EXIT_FAILURE);
    }



    std::thread thread_read_state_amr(thread_read_state_amr_func);
    thread_read_state_amr.detach();

    while (running)
    {
        /* code */
        client_fd = accept(server_fd,(struct sockaddr*)&client_addr,&client_len);
        if(client_fd < 0)
        {
            perror("accept");
            close(server_fd);
            exit(EXIT_FAILURE);
        }

        std::cout << "client address : " << inet_ntoa(client_addr.sin_addr) << " request connection\n";
        if(checkClient(std::string(inet_ntoa(client_addr.sin_addr))))
        {
            client_list.push_back(std::string(inet_ntoa(client_addr.sin_addr)));
            std::thread thread_manage_client(thread_manage_client_func,client_fd,std::string(inet_ntoa(client_addr.sin_addr)));
            thread_manage_client.detach();
        }
        else
        {
            close(client_fd);
        }

    }
    
    cleanup();
    return 0;
}