#include <rclcpp/rclcpp.hpp>
#include <auto_aim_interfaces/msg/recieve_data.hpp>
#include <chrono>
#include <thread>

class GameStateSimulator : public rclcpp::Node
{
public:
    GameStateSimulator() : Node("game_state_simulator")
    {
        publisher_ = this->create_publisher<auto_aim_interfaces::msg::RecieveData>("/recieve_pack", 10);

        // 延迟2秒后发送状态 4，给其他节点时间初始化
        timer_start_ = this->create_wall_timer(
            std::chrono::seconds(1),
            [this]() {
                publish_state(4);
                timer_start_->cancel();
            });

        // 7秒后发送状态 5
        timer_end_ = this->create_wall_timer(
            std::chrono::seconds(30),
            [this]() {
                publish_state(5);
                RCLCPP_INFO(this->get_logger(), "Published game state 5");
                timer_end_->cancel();
            });
    }

private:
    void publish_state(int state)
    {
        auto message = auto_aim_interfaces::msg::RecieveData();
        message.game_state = state;
        publisher_->publish(message);
        RCLCPP_INFO(this->get_logger(), "Published game state %d", state);
    }

    rclcpp::Publisher<auto_aim_interfaces::msg::RecieveData>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_start_;
    rclcpp::TimerBase::SharedPtr timer_end_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GameStateSimulator>());
    rclcpp::shutdown();
    return 0;
}