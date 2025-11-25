#include <cstdio>
#include "Console.hpp"
#include "encos.h"
#include "time.h"
#include "omnipicker.h"
#include "zlac.h"
#include "dyp.h"
#include "motor.h"
extern "C" {
#include "ethercat.h"
}

namespace cr = CppReadline;
using ret = cr::Console::ReturnCode;

int main()
{
    printf("EtherCAT Master(SOEM) Start:\n");
    ethercat_init("enP8p1s0");

    if (ec_slavecount <= 0) {
        printf("Slave not found, program exits!");
        return 1;
    } else {
        printf("Slave Count: %d\r\n", ec_slavecount);
    }

    ethercat_thread_start();
    app_motor_control_thread_start();

    cr::Console cli("[Command] > ");
    cli.registerCommand("help", help);
    cli.registerCommand("Test", Test);
    cli.registerCommand("EncosIdGet", EncosIdGet);
    cli.registerCommand("EncosParamGet", EncosParamGet);
    cli.registerCommand("EncosSetZero", EncosSetZero);
    cli.registerCommand("EncosIdSet", EncosIdSet);
    cli.registerCommand("EncosSpeedSet", EncosSpeedSet);
    cli.registerCommand("EncosPositionSet", EncosPositionSet);
    cli.registerCommand("PickerSetPos", OmniPickerSetPos);
    cli.registerCommand("PickerGetParam", OmniPickerGetParam);
    cli.registerCommand("ZlacSetSpeed", ZLACSetSpeed);
    cli.registerCommand("ZlacEnable", ZLACEnable);
    cli.registerCommand("ZlacClearErr", ZLACClearErr);
    cli.registerCommand("DypTest", DypTest);
    cli.registerCommand("AppWrite", app_motor_write_pos);
    cli.registerCommand("AppStart", app_start);

    int retCode;
    do {
        retCode = cli.readLine();
    } while(retCode != ret::Quit);

    app_motor_control_thread_jion();
    ethercat_thread_jion();
    return 0;
}
