/**
 * scan_motors  –  scan the servo bus for all responding STS3215 IDs
 *
 * Usage:
 *   ros2 run sts3215_control scan_motors /dev/ttyACM0
 *   ros2 run sts3215_control scan_motors /dev/ttyACM0 115200
 *
 * Tries baud rates: 1000000, 115200 (or only the one you pass)
 * Pings every ID from 1..253 and reports any that respond.
 * Also tries broadcast ID 254 as a quick first check (works when
 * only one servo is on the bus).
 */

#include <iostream>
#include <vector>
#include <string>
#include "SCServo.h"

static const std::vector<int> BAUD_RATES = {1000000, 115200, 500000, 250000};

void scanBus(const std::string & port, int baud)
{
    SMS_STS servo;
    if (!servo.begin(baud, port.c_str())) {
        std::cout << "  [SKIP] Could not open " << port << " at " << baud << std::endl;
        return;
    }

    std::cout << "\n=== Scanning " << port << " @ " << baud << " baud ===" << std::endl;

    // Quick broadcast check (only reliable with one servo on bus)
    int bc = servo.Ping(0xFE);
    if (bc != -1) {
        std::cout << "  Broadcast ping responded (single servo detected)" << std::endl;
    }

    std::vector<int> found;
    for (int id = 1; id <= 253; ++id) {
        int ret = servo.Ping(static_cast<u8>(id));
        if (ret != -1) {
            // Read position and voltage to confirm it's live
            int pos  = servo.ReadPos(id);
            int volt = servo.ReadVoltage(id);
            std::cout << "  FOUND  ID=" << id
                      << "  pos=" << pos
                      << "  voltage=" << (volt * 0.1) << "V" << std::endl;
            found.push_back(id);
        }
    }

    if (found.empty()) {
        std::cout << "  No servos responded at this baud rate." << std::endl;
    } else {
        std::cout << "\n  >>> " << found.size() << " servo(s) found at " << baud << " baud <<<" << std::endl;
        std::cout << "  Update motors.yaml:  motor_ids: [";
        for (size_t i = 0; i < found.size(); ++i) {
            std::cout << found[i];
            if (i + 1 < found.size()) std::cout << ", ";
        }
        std::cout << "]" << std::endl;
        std::cout << "  Update launch file:  baud_rate: " << baud << std::endl;
    }

    servo.end();
}

int main(int argc, char ** argv)
{
    if (argc < 2) {
        std::cerr << "Usage: scan_motors <port> [baud_rate]\n"
                  << "  e.g. scan_motors /dev/ttyACM0\n"
                  << "       scan_motors /dev/ttyACM0 115200\n";
        return 1;
    }

    std::string port = argv[1];

    if (argc >= 3) {
        int baud = std::stoi(argv[2]);
        scanBus(port, baud);
    } else {
        for (int baud : BAUD_RATES) {
            scanBus(port, baud);
        }
    }

    std::cout << "\nScan complete." << std::endl;
    return 0;
}
