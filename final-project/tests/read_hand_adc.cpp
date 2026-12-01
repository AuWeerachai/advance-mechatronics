// Host-side ST-LINK reader for live_hand_sharp.py. The game keeps running.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <poll.h>
#include <thread>
#include "CubeProgrammer_API.h"
#include "sensors.h"

static bool readWord(unsigned address, uint32_t &value)
{
    unsigned char *bytes = nullptr;
    if (readMemory(address, &bytes, sizeof(value)) != 0 || bytes == nullptr) return false;
    std::memcpy(&value, bytes, sizeof(value));
    freeLibraryMemory(bytes);
    return true;
}

static int streamSamples()
{
    constexpr unsigned dmaStreamControl = 0x40026410;
    constexpr unsigned dmaPeripheral = 0x40026418;
    constexpr unsigned dmaBuffer = 0x4002641C;
    constexpr unsigned adcSequence = 0x40012234;
    constexpr unsigned adcData = 0x4001224C;
    uint32_t control, peripheral, buffer, sequence;
    if (!readWord(dmaStreamControl, control) || !readWord(dmaPeripheral, peripheral)
        || !readWord(dmaBuffer, buffer) || !readWord(adcSequence, sequence)) {
        std::fputs("Could not read the sensor configuration.\n", stderr);
        return 1;
    }
    // The ball sensor on PA3 is channel 3 in the first ADC3 scan slot.
    if ((control & 1) == 0 || peripheral != adcData
        || (sequence & 31) != 3
        || buffer < 0x20000000 || buffer > 0x2001fffc || (buffer & 1) != 0) {
        std::fputs("The running firmware does not have the PA3 ball ADC scan active.\n", stderr);
        return 1;
    }
    using Clock = std::chrono::steady_clock;
    auto start = Clock::now();
    auto next = start;
    pollfd parent{0, POLLIN, 0};
    while (poll(&parent, 1, 0) == 0) { // Closing the plot closes this pipe.
        uint32_t sample;
        if (!readWord(buffer, sample)) {
            std::fputs("Lost the ADC readings. Check the board connection.\n", stderr);
            return 1;
        }
        unsigned ball = sample & 0xffff;
        if (ball > 4095) {
            std::fputs("Sensor sample is outside the 12-bit ADC range.\n", stderr);
            return 1;
        }
        auto now = Clock::now();
        double elapsed = std::chrono::duration<double>(now - start).count();
        std::printf("%.4f,%u,%u\n", elapsed, ball, (unsigned)calculateBallDistanceMm(ball));
        std::fflush(stdout);
        next = std::max(next + std::chrono::milliseconds(20), now);
        std::this_thread::sleep_until(next);
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 1;
    setDisplayCallbacks({[](){}, [](int, const wchar_t*){}, [](int,int){}});
    setVerbosityLevel(0);
    setLoadersPath(argv[1]);
    debugConnectParameters *list = nullptr;
    int count = getStLinkEnumerationList(&list, 0);
    if (count != 1) {
        std::fputs("Connect one Nucleo by ST-LINK USB and reopen the plot.\n", stderr);
        if (count > 0) deleteInterfaceList();
        return 1;
    }
    auto probe = list[0];
    probe.connectionMode = HOTPLUG_MODE;
    int result = 1;
    if (connectStLink(probe) == 0) {
        result = streamSamples();
        disconnect();
    } else {
        std::fputs("Could not attach to ST-LINK. Check USB and close any active debugger.\n", stderr);
    }
    deleteInterfaceList();
    return result;
}
