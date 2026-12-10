// ak_multi.cpp
// ak_driver.hpp の複数モータの使用例。モータ1とモータ2を、別々のモードで同時に動かす。
//   モータ1: 速度モード +500ERPM / モータ2: 速度モード -500ERPM を3秒
//   -> 全停止 -> モータ1: 位置モード (+45deg) / モータ2: 速度モード 300ERPM を同時に -> 全停止
//
// 実行 (全モータ無負荷で固定。安全のため既定では動かない。run:=true で動作):
//   ros2 run AKmode ak_multi --ros-args -p device_id:=11 -p run:=true
// ak_gamepad_node と同時に動かさないこと (同じ serial_tx_<ID> に出すため上書きし合う)。

#include <chrono>
#include <memory>

#include "ak_driver.hpp"
#include "rclcpp/rclcpp.hpp"

class AkMultiExample : public rclcpp::Node {
public:
    AkMultiExample() : Node("ak_multi") {
        declare_parameter<int>("device_id", 11);
        declare_parameter<bool>("run", false);

        ak_ = std::make_unique<ak::Driver>(this, static_cast<int>(get_parameter("device_id").as_int()));

        if (get_parameter("run").as_bool()) {
            timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() { step(); });
            RCLCPP_INFO(get_logger(), "シーケンス開始");
        } else {
            RCLCPP_INFO(get_logger(), "run:=true を付けると動作します (現在は何もしません)");
        }
    }

private:
    void step() {
        switch (phase_) {
        case 0:  // 2台とも速度モード (逆向き)
            ak_->setVelocity(1, 800.0);
            ak_->setVelocity(2, -800.0);
            RCLCPP_INFO(get_logger(), "モータ1: +800ERPM  モータ2: -800ERPM");
            phase_ = 1; wait_ = 30;
            break;
        case 1:
            if (--wait_ <= 0) { ak_->stopAll(); RCLCPP_INFO(get_logger(), "全停止"); phase_ = 2; wait_ = 10; }
            break;
        case 2:  // モータ1 は位置モード、モータ2 は速度モード (同時に別モード)
            if (--wait_ <= 0) {
                if (ak_->setMode(1, ak::Mode::Position)) {
                    const double base = ak_->feedback(1).pos_deg;
                    ak_->setPosition(1, base + 70.0);
                    ak_->setVelocity(2, 800.0);
                    RCLCPP_INFO(get_logger(), "モータ1: 位置 %.1f -> %.1f deg  モータ2: 速度 300ERPM", base, base + 45.0);
                    phase_ = 3; wait_ = 40;
                } else {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "帰還を待っています (serial_rx)");
                }
            }
            break;
        case 3:
            if (--wait_ <= 0) {
                ak_->stopAll();
                RCLCPP_INFO(get_logger(), "全停止。シーケンス終了");
                timer_->cancel();
            }
            break;
        }
    }

    std::unique_ptr<ak::Driver> ak_;
    rclcpp::TimerBase::SharedPtr timer_;
    int phase_ = 0;
    int wait_ = 0;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AkMultiExample>());
    rclcpp::shutdown();
    return 0;
}
