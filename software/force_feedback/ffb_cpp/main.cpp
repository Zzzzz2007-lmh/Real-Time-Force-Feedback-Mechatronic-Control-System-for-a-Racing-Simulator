#include "odrive_ascii.hpp"
#include <csignal>
#include <fstream>
#include <iostream>
#include <memory>
#include <thread>

namespace {
volatile std::sig_atomic_t stop_requested = 0;
void on_signal(int) { stop_requested = 1; }
struct Options {
    ffb::Config cfg;
    bool ac=false;
    std::string port, csv="ffb_log.csv";
    double hz=100, seconds=10, center=0;
    bool seconds_set=false, center_set=false;
};
void help() {
    std::cout <<
        "Read-only FFB torque calculator (no actuator commands are transmitted).\n"
        "ffb_cpp --sim [--seconds 10]\n"
        "ffb_cpp --ac [--seconds 60] [--port COM5 --center-turns 0.0]\n"
        "Options: --full-scale N --gain N --sign 1|-1 --torque-limit N\n"
        "         --slew N --cutoff-hz N --damping N --soft-k N --soft-c N\n"
        "         --lock-deg N --soft-zone-deg N --max-speed-deg-s N\n"
        "         --hz N --csv path --seconds N (0 = until Ctrl+C)\n"
        "All torque/angle/speed limits are MONITOR parameters, not certified ratings.\n";
}
double number(const std::string& s) {
    std::size_t n=0;
    double v=std::stod(s,&n);
    if(n!=s.size() || !std::isfinite(v)) throw std::invalid_argument("Invalid number: "+s);
    return v;
}
Options parse(int argc,char** argv) {
    Options o; bool mode_seen=false;
    for(int i=1;i<argc;++i) {
        std::string key=argv[i];
        if(key=="--sim" || key=="--ac") {
            if(mode_seen) throw std::invalid_argument("Select exactly one mode");
            o.ac=key=="--ac"; mode_seen=true; continue;
        }
        if(i+1>=argc) throw std::invalid_argument("Missing value: "+key);
        std::string v=argv[++i];
        if(key=="--port") {
            // Only a real COM name is allowed, not an arbitrary Windows path.
            if(v.size()<4 || v.substr(0,3)!="COM" ||
               v.find_first_not_of("0123456789",3)!=std::string::npos)
                throw std::invalid_argument("Expected COM port name, e.g. COM5");
            o.port=v;
        } else if(key=="--csv") o.csv=v;
        else if(key=="--center-turns") {o.center=number(v);o.center_set=true;}
        else if(key=="--hz") o.hz=number(v);
        else if(key=="--seconds") {o.seconds=number(v);o.seconds_set=true;}
        else if(key=="--full-scale") o.cfg.full_scale=number(v);
        else if(key=="--gain") o.cfg.gain=number(v);
        else if(key=="--sign") o.cfg.game_sign=number(v);
        else if(key=="--torque-limit") o.cfg.torque_limit=number(v);
        else if(key=="--slew") o.cfg.slew=number(v);
        else if(key=="--cutoff-hz") o.cfg.cutoff_hz=number(v);
        else if(key=="--damping") o.cfg.damping=number(v);
        else if(key=="--soft-k") o.cfg.soft_k=number(v);
        else if(key=="--soft-c") o.cfg.soft_c=number(v);
        else if(key=="--lock-deg") o.cfg.half_travel=ffb::radians(number(v)/2.0);
        else if(key=="--soft-zone-deg") o.cfg.soft_zone=ffb::radians(number(v));
        else if(key=="--max-speed-deg-s") o.cfg.max_speed=ffb::radians(number(v));
        else throw std::invalid_argument("Unknown option: "+key);
    }
    if(!o.seconds_set && o.ac) o.seconds=0;
    if(o.hz<20 || o.hz>500 || o.seconds<0 || o.csv.empty())
        throw std::invalid_argument("Require 20..500 Hz, seconds >= 0, CSV path");
    if(!o.port.empty() && (!o.ac || !o.center_set))
        throw std::invalid_argument("--port requires --ac and explicit --center-turns");
    o.cfg.validate();
    return o;
}
}

int main(int argc,char** argv) {
    if(argc==2 && std::string(argv[1])=="--help") {help();return 0;}
    try {
        const auto o=parse(argc,argv);
        ffb::TorqueEngine engine(o.cfg);
        std::signal(SIGINT,on_signal);
        std::signal(SIGTERM,on_signal);
#ifdef _WIN32
        ffb::AcReader ac;
        std::unique_ptr<ffb::OdriveFeedback> serial;
        if(!o.port.empty()) serial=std::make_unique<ffb::OdriveFeedback>(o.port);
#else
        if(o.ac) throw std::runtime_error("Assetto Corsa shared memory reader requires Windows");
#endif
        std::ofstream csv(o.csv);
        if(!csv) throw std::runtime_error("Could not open CSV log");
        csv.imbue(std::locale::classic());
        csv << std::setprecision(9)
            << "time_s,dt_s,game_live,game_fresh,raw_ff,angle_rad,velocity_rad_s,"
            << "wheel_source,status,normalized,filtered,game_nm,damping_nm,soft_stop_nm,"
            << "target_nm,command_nm,ascii_preview\n";
        std::cerr<<"MONITOR ONLY. No torque or axis-enable commands are sent.\n";
        if(o.ac && o.port.empty())
            std::cerr<<"No physical encoder. Preview assumes a stationary centered wheel; "
                     <<"wheel-dependent effects are not validated.\n";
        using ffb::Clock;
        const std::chrono::duration<double> period(1/o.hz);
        const auto step=std::chrono::duration_cast<Clock::duration>(period);
        auto start=Clock::now(), last=start-step, next=start;
        double last_print=-1.0;
        while(!stop_requested) {
            auto now=Clock::now();
            double t=std::chrono::duration<double>(now-start).count();
            if(o.seconds>0 && t>=o.seconds) break;
            ffb::GameSample g;
            ffb::WheelSample w;
            std::string source;
            if(!o.ac) {
                // Deterministic signal + wheel motion; simulate stale game 4-5 s.
                g={1.3*std::sin(2*ffb::pi*0.7*t),true,!(t>=4 && t<5)};
                w={0.2*std::sin(2*ffb::pi*0.3*t),
                   0.2*2*ffb::pi*0.3*std::cos(2*ffb::pi*0.3*t),true};
                source="sim";
            } else {
#ifdef _WIN32
                if(serial) { w=serial->read(o.center); source="encoder"; }
                else {w={0,0,true};source="assumed_center";}
                // Acquire game last, after the potentially blocking wheel read.
                g=ac.read();
#endif
            }
            now=Clock::now();
            const double dt=std::chrono::duration<double>(now-last).count();
            t=std::chrono::duration<double>(now-start).count();
            last=now;
            auto r=engine.update(g,w,dt);
            // This is a preview string ONLY. The program has no torque-write path.
            auto cmd=ffb::torque_command(r.command);
            cmd.pop_back();
            csv<<t<<','<<dt<<','<<g.live<<','<<g.fresh<<','<<g.raw<<','
               <<w.angle<<','<<w.speed<<','<<source<<','<<ffb::name(r.status)<<','
               <<r.normalized<<','<<r.filtered<<','<<r.game<<','<<r.damping<<','
               <<r.soft_stop<<','<<r.target<<','<<r.command<<','<<cmd<<'\n';
            if(!csv) throw std::runtime_error("CSV write failed");
            if(t-last_print>=0.5) {
                std::cout<<std::fixed<<std::setprecision(3)
                         <<"t="<<t<<" raw="<<g.raw<<" target="<<r.target
                         <<" preview="<<r.command<<" Nm "<<ffb::name(r.status)<<'\n';
                last_print=t;
            }
            // Skip missed deadlines; don't issue catch-up bursts.
            next+=step;
            if(next<now) next=now+step;
            std::this_thread::sleep_until(next);
        }
        csv.flush();
        if(!csv) throw std::runtime_error("CSV flush failed");
        std::cout<<"Log saved to "<<o.csv<<"\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"Error: "<<e.what()<<'\n';return 1;
    }
}
