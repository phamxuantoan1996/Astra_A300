#ifndef BOARD_EXTENSION_MODBUS_H
#define BOARD_EXTENSION_MODBUS_H

#include <unistd.h>
#include <cstring>
#include <list>
#include <string>
#include <thread>
#include <chrono>
#include <mutex>
#include <condition_variable>

#include <modbus/modbus.h>
#include <iostream>

#define MODBUS_RTU_PARITY_NONE 'N'
#define MODBUS_RTU_PARITY_EVEN 'E'
#define MODBUS_RTU_PARITY_ODD 'O'
#define MODBUS_POLL_TIME 50 //ms


using namespace std;

struct Reg_Structure
{
    /* data */
    uint16_t num_of_regs;
    uint16_t start_addr;
    uint16_t *regs;
};

struct Input_Regs_RTU_Structure
{
    /* data */
    struct Reg_Structure reg;
    uint8_t slave_id;
    bool isValid;
};

struct Hold_Regs_Structure
{
    /* data */
    struct Reg_Structure reg;
    uint8_t slave_id;
};


class IBoard_Extension_Modbus
{
private:
    /* data */
protected:
    mutex mutex_modbus_poll;
public:
    virtual void startPoll(void) = 0;
    virtual ~IBoard_Extension_Modbus() = default;
};




class Board_Extension_RTU : public IBoard_Extension_Modbus
{
    private:
        /* data */
        string com_port;
        uint32_t baudrate;
        char parity;
        uint8_t data_bit;
        uint8_t stop_bit;
        modbus_t *ctx;
        list<Input_Regs_RTU_Structure> list_input_regs;
        list<Hold_Regs_Structure> list_write_holding_regs;
        /* method */ 
        void thread_poll_func(void);
        bool connect(void);
    public:
        Board_Extension_RTU(string COM,uint32_t baudrate,char parity, int data_bit, int stop_bit);
        ~Board_Extension_RTU() override;
        void startPoll(void) override;
        bool addInputRegsToPoll(uint8_t slave,uint16_t start_addr,uint16_t num_of_regs);
        void readInputRegs(uint8_t slave_id,uint16_t start_address,uint16_t num_of_regs,uint16_t **reg);
        bool writeHoldingReg(uint8_t slave_id,uint16_t start_address,uint16_t num_of_regs,uint16_t *reg);
};

#endif
