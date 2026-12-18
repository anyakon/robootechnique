#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "example_interfaces/msg/int64.hpp"

class NumberPublisherNode : public rclcpp::Node
{
public:
    NumberPublisherNode() : Node("number_publisher")
    {
        auto param_desc_use_random = rcl_interfaces::msg::ParameterDescriptor();
        param_desc_use_random.description = "Use random";
        this->declare_parameter("use_random", true, param_desc_use_random);
        auto param_desc_number_to_publish = rcl_interfaces::msg::ParameterDescriptor();
        param_desc_number_to_publish.description = "Number value";
        this->declare_parameter("number_to_publish", 0, param_desc_number_to_publish);
        auto param_desc_publish_frequency = rcl_interfaces::msg::ParameterDescriptor();
        param_desc_publish_frequency.description = "Publish frequency";
        this->declare_parameter("publish_frequency", 2.0, param_desc_publish_frequency);
        use_random = this->get_parameter("use_random").as_bool();
        number_to_publish = this->get_parameter("number_to_publish").as_int();
        publish_frequency = this->get_parameter("publish_frequency").as_double();
        publisher = this->create_publisher<example_interfaces::msg::Int64>("number", 10);
        timer = this->create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / publish_frequency)),
                                         std::bind(&NumberPublisherNode::publishNumber, this));
        RCLCPP_INFO(this->get_logger(), "CPP version has been started");
    }

private:
    void publishNumber()
    {
        auto msg = example_interfaces::msg::Int64();
        msg.data = use_random ? std::rand() % 100 + 1 : number_to_publish;
        publisher->publish(msg);
    }

    bool use_random;
    int number_to_publish;
    double publish_frequency;
    rclcpp::Publisher<example_interfaces::msg::Int64>::SharedPtr publisher;
    rclcpp::TimerBase::SharedPtr timer;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NumberPublisherNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
