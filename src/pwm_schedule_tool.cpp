#include "ptm/pwm_schedule.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    if (argc != 3 || std::string(argv[1]) != "--validate") {
        std::cerr << "usage: ptm_pwm_schedule_tool --validate <schedule.json>\n";
        return 2;
    }
    try {
        std::ifstream in(argv[2]);
        if (!in) throw std::runtime_error("cannot open schedule file");
        const auto j = nlohmann::json::parse(in);
        const int schema_version = j.value("schema_version", 1);\n        if (schema_version != 1) throw std::runtime_error("unsupported PWM schedule schema_version");\n        ptm::PwmSchedule s;
        s.asynchronous_to_synchronous_hz = j.at("asynchronous_to_synchronous_hz").get<double>();
        s.synchronous_to_one_pulse_hz = j.at("synchronous_to_one_pulse_hz").get<double>();
        s.hysteresis_hz = j.at("hysteresis_hz").get<double>();
        s.asynchronous_carrier_hz = j.at("asynchronous_carrier_hz").get<double>();
        s.synchronous_pulse_ratio = j.at("synchronous_pulse_ratio").get<int>();
        ptm::validate_pwm_schedule(s);
        std::cout << "valid PWM schedule (generic assumptions; not vehicle-calibrated)\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "invalid PWM schedule: " << e.what() << '\n';
        return 1;
    }
}
