#ifndef _PGV100R_H
#define _PGV100R_H
#include <iostream>
#include <fcntl.h>      // open
#include <termios.h>    // termios, tcgetattr, tcsetattr
#include <unistd.h>     // read, write, close
#include <cstring>      // memset
#include <cstdio>       // printf
#include <string>

#define BAUDRATE_115200 B115200
#define BAUDRATE_9600 B9600
#define BAUDRATE_38400 B38400
#define BAUDRATE_57600 B57600

using namespace std;

class pgv100r
{
private:
    /* data */
    string port_serial;
    uint32_t baudrate;
    int serial_port;
    uint32_t datamatrix;
    bool isValid;
    
    uint8_t calculateCRC(uint8_t *buffer);
    uint64_t decodeResponse(uint8_t *buffer);
    
public:
    pgv100r(string port_serial,uint32_t baudrate);
    ~pgv100r();
    bool readDataMatrix(void);
    uint32_t getDataMatrix(void);
    bool connectToPVG(void);
    void disconnectPGV(void);
    bool getIsValid(void);
    void clearValid(void);
};
#endif