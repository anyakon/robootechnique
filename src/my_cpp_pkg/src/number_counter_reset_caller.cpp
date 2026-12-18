#include "rclcpp/rclcpp.hpp"
#include "example_interfaces/srv/set_bool.hpp"

class NumberCounterResetCallerNode : public rclcpp::Node
{
public:
    NumberCounterResetCallerNode() : Node("add_two_ints_client")
    {
        clientCbGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        client = this->create_client<example_interfaces::srv::SetBool>("reset_counter", rmw_qos_profile_services_default, clientCbGroup);
        timerCbGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        timer = this->create_wall_timer(std::chrono::seconds(3),
                                         std::bind(&NumberCounterResetCallerNode::callNumberCounterReset, this),
                                         timerCbGroup);
        RCLCPP_INFO(this->get_logger(), "CPP version has been started");
    }

private:
    rclcpp::Client<example_interfaces::srv::SetBool>::SharedPtr client;
    rclcpp::CallbackGroup::SharedPtr clientCbGroup;
    rclcpp::TimerBase::SharedPtr timer;
    rclcpp::CallbackGroup::SharedPtr timerCbGroup;

    void callNumberCounterReset()
    {
        RCLCPP_DEBUG(this->get_logger(), "Sending request");
        auto request = std::make_shared<example_interfaces::srv::SetBool::Request>();
        request->data = true;
        if (client->service_is_ready())
        {
            auto future = client->async_send_request(request);
            try
            {
                auto response = future.get();
                RCLCPP_INFO(this->get_logger(), response->message.c_str());
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(this->get_logger(), "Service call failed");
            }
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Server Number Counter not ready");
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NumberCounterResetCallerNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    RCLCPP_INFO(node->get_logger(), "Starting client node, shut down with CTRL-C");
    executor.spin();
    RCLCPP_INFO(node->get_logger(), "Keyboard interrupt, shutting down.\n");
    rclcpp::shutdown();
    return 0;
}
