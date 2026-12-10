// ak_driver.hpp
// 他のノード/ファイルから CubeMars AK を使うための部品 (ros2can の serial_tx_<ID> / serial_rx_<ID> 経由)。
// 自分のノードの中に作るだけで、publish・帰還の購読・周期送信を内部で行う。
// 1台のマイコン (= 1つの device_id) につないだ最大4台のモータを、1つの Driver でまとめて扱える。
//
//   #include "ak_driver.hpp"
//
//   class MyNode : public rclcpp::Node {
//     MyNode() : Node("my_node") {
//       ak_ = std::make_unique<ak::Driver>(this, /*device_id=*/11);   // motor は省略で 1
//     }
//     void foo() {
//       // --- 1台だけ使う (モータ番号を省略 = コンストラクタで指定した1台) ---
//       ak_->setMode(ak::Mode::Velocity);   ak_->setVelocity(500.0);   // [ERPM]
//       ak_->setMode(ak::Mode::Position);   ak_->setPosition(90.0);    // [deg]
//       ak_->stop();
//
//       // --- 複数台 (先頭にモータ番号 1-4) ---
//       ak_->setVelocity(1, 500.0);          // モータ1: 速度モード
//       ak_->setPosition(2, 90.0);           // モータ2: 位置モード (同時に別モードで動かせる)
//       ak_->setMode(3, ak::Mode::Position); // モータ3
//       ak_->stopAll();
//     }
//     std::unique_ptr<ak::Driver> ak_;
//   };
//
// 注意:
//  - 1つの device_id (= serial_tx_<ID>) に対して Driver は1つだけ作る。
//    同じトピックに別ノード (ak_gamepad_node など) も出すと指令が上書きし合う。
//  - 使わないモータには自動で速度0を出し続ける (ファームが全モータに毎周期指令を出すため)。
//  - シングルスレッド executor (rclcpp::spin の既定) で使うこと。
//  - 終了時 (Ctrl+C) には、コンテキストが閉じる前にゼロ指令を送る。
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "ak_control.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"

namespace ak {

class Driver {
public:
    using Msg = std_msgs::msg::Int16MultiArray;
    static constexpr int kMaxMotors = 4;

    // node: 自分のノード (this)   device_id: ファームの DEVICE_ID
    // motor: モータ番号を省略した呼び出しが対象にする1台 (1-4)
    Driver(rclcpp::Node* node, int device_id, int motor = 1,
           ControlParams params = ControlParams(), int period_ms = 10)
        : ctrls_(makeControllers(params)),
          default_motor_(motor),
          period_s_(period_ms / 1000.0),
          shared_(std::make_shared<Shared>()) {
        const std::string id = std::to_string(device_id);
        shared_->pub = node->create_publisher<Msg>("serial_tx_" + id, 10);
        sub_ = node->create_subscription<Msg>(
            "serial_rx_" + id, 10, [this](const Msg::SharedPtr m) {
                if (m->data.size() < static_cast<size_t>(kSlots)) return;
                for (auto& c : ctrls_) c.setFeedback(m->data.data());   // 各モータが自分のスロットを読む
            });
        timer_ = node->create_wall_timer(std::chrono::milliseconds(period_ms), [this]() { tick(); });

        // Ctrl+C でコンテキストが閉じる前にゼロ指令 (ファームは最後の指令を保持し続けるため)。
        // Driver が先に破棄されても安全なよう weak_ptr で参照する。
        std::weak_ptr<Shared> weak = shared_;
        rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback([weak]() {
            if (auto s = weak.lock()) {
                s->stopping = true;
                Msg zero;
                zero.data.assign(kSlots, 0);
                for (int i = 0; i < 5; ++i) {
                    s->pub->publish(zero);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
            }
        });
    }

    // ================= モータ番号つき (1-4) =================
    // 位置モードはフィードバック未受信だと false (速度モードは常に true)。
    bool setMode(int motor, Mode m) { return ctrl(motor).setMode(m); }
    Mode mode(int motor) const { return ctrl(motor).mode(); }

    // 呼ぶとそのモードに切り替わる
    void setVelocity(int motor, double erpm) { ctrl(motor).setVelocity(erpm); }   // ±max_erpm に制限
    void setPosition(int motor, double deg) { ctrl(motor).setPosition(deg); }     // ±3200 に制限
    void stop(int motor) { ctrl(motor).stop(); }                                  // 速度 0

    bool hasFeedback(int motor) const { return ctrl(motor).hasFeedback(); }
    const Feedback& feedback(int motor) const { return ctrl(motor).feedback(); }
    double targetDeg(int motor) const { return ctrl(motor).targetDeg(); }
    Controller& controller(int motor) { return ctrl(motor); }

    // 全モータ (1-4) を速度0で停止
    void stopAll() { for (auto& c : ctrls_) c.stop(); }

    // ================= モータ番号を省略 (コンストラクタで指定した1台) =================
    bool setMode(Mode m) { return setMode(default_motor_, m); }
    Mode mode() const { return mode(default_motor_); }
    void setVelocity(double erpm) { setVelocity(default_motor_, erpm); }
    void setPosition(double deg) { setPosition(default_motor_, deg); }
    void stop() { stop(default_motor_); }
    bool hasFeedback() const { return hasFeedback(default_motor_); }
    const Feedback& feedback() const { return feedback(default_motor_); }
    double targetDeg() const { return targetDeg(default_motor_); }
    Controller& controller() { return controller(default_motor_); }

private:
    struct Shared {
        rclcpp::Publisher<Msg>::SharedPtr pub;
        std::atomic<bool> stopping{false};
    };

    static int index(int motor) { return std::min(std::max(motor, 1), kMaxMotors) - 1; }
    Controller& ctrl(int motor) { return ctrls_[index(motor)]; }
    const Controller& ctrl(int motor) const { return ctrls_[index(motor)]; }

    static ControlParams withMotor(ControlParams p, int motor_index) {
        p.motor_index = motor_index;
        return p;
    }
    static std::array<Controller, kMaxMotors> makeControllers(const ControlParams& p) {
        return {{Controller(withMotor(p, 0)), Controller(withMotor(p, 1)),
                 Controller(withMotor(p, 2)), Controller(withMotor(p, 3))}};
    }

    void tick() {
        if (shared_->stopping) return;
        // 各モータは自分のスロット ([m] と [4+m]) だけを書く。他は0 (= 速度0)
        std::array<int16_t, kSlots> out{};
        for (int m = 0; m < kMaxMotors; ++m) {
            std::array<int16_t, kSlots> tmp;
            ctrls_[m].update(period_s_, tmp);
            out[m] = tmp[m];
            out[kModeOffset + m] = tmp[kModeOffset + m];
        }
        Msg msg;
        msg.data.assign(out.begin(), out.end());
        shared_->pub->publish(msg);
    }

    std::array<Controller, kMaxMotors> ctrls_;
    int default_motor_;
    double period_s_;
    std::shared_ptr<Shared> shared_;
    rclcpp::Subscription<Msg>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ak
