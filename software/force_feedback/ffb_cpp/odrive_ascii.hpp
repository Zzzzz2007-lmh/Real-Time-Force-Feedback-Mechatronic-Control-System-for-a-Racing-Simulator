#pragma once
#include "ac_shared_memory.hpp"
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>

namespace ffb {
inline std::string torque_command(double torque) {
    if (!std::isfinite(torque)) throw std::invalid_argument("Invalid torque");
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "c 0 " << std::fixed << std::setprecision(6) << torque << '\n';
    return out.str();
}
inline WheelSample parse_feedback(const std::string& line, double center_turns) {
    std::istringstream in(line);
    in.imbue(std::locale::classic());
    double turns = 0, turns_per_second = 0;
    char extra;
    if (!(in >> turns >> turns_per_second) || (in >> extra) ||
        !std::isfinite(turns) || !std::isfinite(turns_per_second) ||
        !std::isfinite(center_turns)) return {};
    const double angle = (turns - center_turns) * 2 * pi;
    const double speed = turns_per_second * 2 * pi;
    if (!std::isfinite(angle) || !std::isfinite(speed)) return {};
    return {angle, speed, true};
}
}

#ifdef _WIN32
namespace ffb {
/* Deliberately feedback-only. Does not send torque, enable an axis,
   change configuration, clear faults or feed the motor watchdog. */
class OdriveFeedback {
    HANDLE serial_ = INVALID_HANDLE_VALUE;
    void fail(const char* what) { close(); throw std::runtime_error(what); }
public:
    explicit OdriveFeedback(const std::string& port, unsigned baud = 115200) {
        std::string path = "\\\\.\\" + port;
        serial_ = CreateFileA(path.c_str(),GENERIC_READ|GENERIC_WRITE,0,nullptr,
                             OPEN_EXISTING,0,nullptr);
        if(serial_ == INVALID_HANDLE_VALUE) throw std::runtime_error("Cannot open COM port");
        DCB dcb{}; dcb.DCBlength=sizeof(DCB);
        if(!GetCommState(serial_, &dcb)) fail("GetCommState failed");
        dcb.BaudRate=baud; dcb.ByteSize=8; dcb.Parity=NOPARITY; dcb.StopBits=ONESTOPBIT;
        dcb.fBinary=TRUE; dcb.fParity=FALSE;
        dcb.fOutxCtsFlow=FALSE; dcb.fOutxDsrFlow=FALSE;
        dcb.fDtrControl=DTR_CONTROL_DISABLE; dcb.fRtsControl=RTS_CONTROL_DISABLE;
        dcb.fOutX=FALSE; dcb.fInX=FALSE; dcb.fDsrSensitivity=FALSE;
        dcb.fAbortOnError=FALSE; dcb.fNull=FALSE; dcb.fErrorChar=FALSE;
        if(!SetCommState(serial_, &dcb)) fail("SetCommState failed");
        COMMTIMEOUTS t{};
        t.ReadIntervalTimeout=MAXDWORD;
        t.ReadTotalTimeoutMultiplier=0;
        t.ReadTotalTimeoutConstant=5; // bounded short read; overall deadline below
        t.WriteTotalTimeoutConstant=20;
        if(!SetCommTimeouts(serial_, &t)) fail("SetCommTimeouts failed");
    }
    OdriveFeedback(const OdriveFeedback&) = delete;
    OdriveFeedback& operator=(const OdriveFeedback&) = delete;
    ~OdriveFeedback() { close(); }
    void close() {
        if(serial_ != INVALID_HANDLE_VALUE) CloseHandle(serial_);
        serial_ = INVALID_HANDLE_VALUE;
    }
    WheelSample read(double center_turns) {
        using namespace std::chrono_literals;
        if(serial_ == INVALID_HANDLE_VALUE) return {};
        // Serial requests have no sequence number. On error/timeout we
        // permanently close the session instead of matching a late reply.
        if(!PurgeComm(serial_, PURGE_RXCLEAR)) { close(); return {}; }
        constexpr char request[] = "f 0\n";
        DWORD count=0;
        const auto deadline=Clock::now()+40ms;
        if(!WriteFile(serial_, request, sizeof(request)-1, &count, nullptr) ||
           count != sizeof(request)-1) { close(); return {}; }
        std::string line;
        while(Clock::now() < deadline && line.size()<96) {
            char ch=0;
            if(!ReadFile(serial_, &ch, 1, &count, nullptr)) { close(); return {}; }
            if(!count) continue;
            if(ch=='\n') {
                if(Clock::now() >= deadline) { close(); return {}; }
                const auto sample=parse_feedback(line,center_turns);
                if(!sample.valid) close();
                return sample;
            }
            if(ch!='\r') line+=ch;
        }
        close(); return {};
    }
};
}
#endif
