#include "ptm/master_controller.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

int main() {
    using namespace ptm;
    try {
        if (master_controller_labels.size() != 15) throw std::runtime_error("expected 15 controller positions");
        const auto eb = master_controller_command("EB");
        if (eb.action != MasterControllerAction::EmergencyBrake || eb.demand != 1.0)
            throw std::runtime_error("EB mapping failed");

        const auto b8 = master_controller_command("B8");
        if (b8.action != MasterControllerAction::ServiceBrake ||
            std::abs(b8.demand - 1.0) > 1e-12)
            throw std::runtime_error("B8 maximum service brake mapping failed");

        double previous = b8.demand;
        for (int level = 7; level >= 1; --level) {
            const auto c = master_controller_command("B" + std::to_string(level));
            if (c.action != MasterControllerAction::ServiceBrake || !(c.demand < previous) ||
                std::abs(c.demand - static_cast<double>(level) / 8.0) > 1e-12)
                throw std::runtime_error("service brake mapping/order failed");
            previous = c.demand;
        }
        const auto neutral = master_controller_command("N");
        if (neutral.action != MasterControllerAction::Neutral || neutral.demand != 0.0)
            throw std::runtime_error("neutral mapping failed");
        for (int level = 1; level <= 5; ++level) {
            const auto c = master_controller_command("P" + std::to_string(level));
            if (c.action != MasterControllerAction::Power ||
                std::abs(c.demand - static_cast<double>(level) / 5.0) > 1e-12)
                throw std::runtime_error("power mapping failed");
        }
        bool rejected = false;
        try { (void)master_controller_command("P6"); } catch (const std::invalid_argument&) { rejected = true; }
        if (!rejected) throw std::runtime_error("invalid position was accepted");
        std::cout << "master controller mapping: PASS (EB, B8-B1, N, P1-P5)\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "master controller mapping: FAIL: " << e.what() << '\n';
        return 1;
    }
}
