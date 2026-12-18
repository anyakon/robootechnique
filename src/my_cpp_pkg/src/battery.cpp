#include "rclcpp/rclcpp.hpp"
#include "my_robot_interfaces/srv/set_led.hpp"

using std::placeholders::_1;

class BatteryNode : public rclcpp::Node
{
public:
    BatteryNode() : Node("battery")
    {
        clientCbGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        client = this->create_client<my_robot_interfaces::srv::SetLed>("set_led", rmw_qos_profile_services_default, clientCbGroup);
        timerCbGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        timer = nullptr;
        RCLCPP_INFO(this->get_logger(), "CPP version has been started");
        changeState(false);
    }

private:
    rclcpp::Client<my_robot_interfaces::srv::SetLed>::SharedPtr client;
    rclcpp::CallbackGroup::SharedPtr clientCbGroup;
    rclcpp::TimerBase::SharedPtr timer;
    rclcpp::CallbackGroup::SharedPtr timerCbGroup;
    std::future<void> async;

    void callSetLed(bool state)
    {
        RCLCPP_DEBUG(this->get_logger(), "Sending request");
        auto request = std::make_shared<my_robot_interfaces::srv::SetLed::Request>();
        request->led_number = 3;
        request->state = state;
        auto future = client->async_send_request(request);
        try
        {
            auto response = future.get();
            if (response->success)
            {
                RCLCPP_INFO(this->get_logger(), "Set led %s complete", state ? "ON" : "OFF");
            }
            else
            {
                RCLCPP_ERROR(this->get_logger(), "Set led failed");
            }
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Service call failed");
        }
    }

    void changeState(bool state)
    {
        if (timer != nullptr)
        {
            timer->cancel();
        }
        int next_period;
        if (state)
        {
            RCLCPP_INFO(this->get_logger(), "Battery is empty! Charging the battery...");
            next_period = 6;
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "Battery is ready!");
            next_period = 4;
        }
        timer = this->create_wall_timer(
            std::chrono::seconds(next_period),
            [this, state]()
            { changeState(!state); },
            timerCbGroup);
        if (client->service_is_ready())
        {
            if (async.valid())
            {
                auto status = async.wait_for(std::chrono::seconds::zero());
                if (status != std::future_status::ready)
                {
                    RCLCPP_ERROR(this->get_logger(), "Client request overlap");
                    return;
                }
                async.get();
            }
            async = std::async(std::launch::async, std::bind(&BatteryNode::callSetLed, this, state));
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Server Set Led not ready");
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<BatteryNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    RCLCPP_INFO(node->get_logger(), "Starting client node, shut down with CTRL-C");
    executor.spin();
    RCLCPP_INFO(node->get_logger(), "Keyboard interrupt, shutting down.\n");
    rclcpp::shutdown();
    return 0;
}
