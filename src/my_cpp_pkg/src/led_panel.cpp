#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "my_robot_interfaces/msg/led_states.hpp"
#include "my_robot_interfaces/srv/set_led.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

class LedPanelNode : public rclcpp::Node
{
public:
    LedPanelNode()
        : Node("led_panel")
    {
        auto param_desc_led_states = rcl_interfaces::msg::ParameterDescriptor();
        param_desc_led_states.description="Initial led states";
        this->declare_parameter("led_states", std::vector<bool>({false, false, false}), param_desc_led_states);
        led_states = this->get_parameter("led_states").as_bool_array();
        max_leds = my_robot_interfaces::msg::LedStates().led_states.size();
        if (led_states.size() > max_leds)
        {
            RCLCPP_INFO(this->get_logger(), "Supported only %zd leds", max_leds);
        }
        server = this->create_service<my_robot_interfaces::srv::SetLed>(
            "set_led", std::bind(&LedPanelNode::callbackSetLed, this, _1, _2));
        publisher = this->create_publisher<my_robot_interfaces::msg::LedStates>("led_states", 10);
        timer = this->create_wall_timer(std::chrono::milliseconds(500),
                                         std::bind(&LedPanelNode::publishLedStates, this));
        RCLCPP_INFO(this->get_logger(), "CPP version has been started");
    }

private:
    void callbackSetLed(const my_robot_interfaces::srv::SetLed::Request::SharedPtr request,
                        const my_robot_interfaces::srv::SetLed::Response::SharedPtr response)
    {
        if ((request->led_number > 0) && (request->led_number <= max_leds))
        {
            led_states[request->led_number - 1] = request->state;
            response->success = true;
            RCLCPP_INFO(this->get_logger(), "Set led %u %s", request->led_number, request->state ? "ON" : "OFF");
        }
        else
        {
            response->success = false;
            RCLCPP_ERROR(this->get_logger(), "Wrong led number %u", request->led_number);
        }
        response->success = true;
    }

    void publishLedStates()
    {
        auto msg = my_robot_interfaces::msg::LedStates();
        std::copy_n(led_states.begin(), msg.led_states.size(), msg.led_states.begin());
        publisher->publish(msg);
    }

    std::vector<bool> led_states;
    size_t max_leds;
    rclcpp::Service<my_robot_interfaces::srv::SetLed>::SharedPtr server;
    rclcpp::Publisher<my_robot_interfaces::msg::LedStates>::SharedPtr publisher;
    rclcpp::TimerBase::SharedPtr timer;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LedPanelNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
