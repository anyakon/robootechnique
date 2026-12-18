#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/qos_event.hpp"

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

using namespace rcl_interfaces::msg;
using namespace std_msgs::msg;
using namespace std_srvs::srv;

#define PARAM_VALUE 0

#define PERIOD_WRITE 1
#define PERIOD_WRITE_QOS 1
#define PERIOD_TAKE 1
#define PERIOD_STATE_MACHINE_MS 100

#define ARG_VALUE true

template <typename... Args>
static std::string string_format(const std::string &format, Args... args)
{
    int len = std::snprintf(nullptr, 0, format.c_str(), args...) + 1; // Extra space for '\0'
    if (len <= 0)
    {
        throw std::runtime_error("Error during formatting");
    }
    auto size = static_cast<size_t>(len);
    std::unique_ptr<char[]> buf(new char[size]);
    std::snprintf(buf.get(), size, format.c_str(), args...);
    return std::string(buf.get(), buf.get() + size - 1); // We don't want the '\0' inside
}

class TemplateNode : public rclcpp::Node
{
public:
    TemplateNode() : Node("template_node")
    {
        auto paramDesc = ParameterDescriptor();
        paramDesc.type = ParameterType::PARAMETER_INTEGER;
        paramDesc.description = "Parameter description";
        this->declare_parameter("parameter", PARAM_VALUE, paramDesc);

        // Topics write
        publisher = this->create_publisher<Bool>("topic_write", rclcpp::SensorDataQoS());

        const rmw_qos_profile_t publisherQosProfile = {
            RMW_QOS_POLICY_HISTORY_KEEP_LAST, // Can limit the publisher message queue size with the value given below
            5,
            RMW_QOS_POLICY_RELIABILITY_RELIABLE,       // Enables the 'message_lost' callback in the subscriber
            RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL, // Try to keep messages for the late-subscribers
            {1LL, 0LL},
            {0LL, 0LL},                                // Determines how long the message will wait in the publisher queue before silently disappear
            RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC, // Enables the 'liveliness' callback both in the publisher and in the subscriber
            {0LL, 0LL},
            false};
        const auto publisherQosObject = rclcpp::QoS(
            rclcpp::QoSInitialization(
                publisherQosProfile.history,
                publisherQosProfile.depth),
            publisherQosProfile);

        rclcpp::PublisherOptions publisherQosOptions;
        publisherQosOptions.event_callbacks.deadline_callback = std::bind(&TemplateNode::callbackWriteQosDeadline, this, _1);
        publisherQosOptions.event_callbacks.liveliness_callback = std::bind(&TemplateNode::callbackWriteQosLiveliness, this, _1);

        publisherQos = this->create_publisher<Bool>("topic_write_qos", publisherQosObject, publisherQosOptions);

        // Topics read
        subscriber = this->create_subscription<Bool>(
            "topic_read", rclcpp::SensorDataQoS(),
            std::bind(&TemplateNode::callbackRead, this, _1));

        const rmw_qos_profile_t subscriberQosProfile = {
            RMW_QOS_POLICY_HISTORY_KEEP_LAST, // Can limit the subscriber message queue size with the value given below
            5,
            RMW_QOS_POLICY_RELIABILITY_RELIABLE,       // Should match the publisher
            RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL, // Should match the publisher
            {0LL, 0LL},                                // Should match the publisher
            {0LL, 0LL},                                // Determines how long the message will wait in the subscriber queue before silently disappear
            RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC, // Should match the publisher
            {0LL, 0LL},                                // Should match the publisher
            false};
        const auto subscriberQosObject = rclcpp::QoS(
            rclcpp::QoSInitialization(
                subscriberQosProfile.history,
                subscriberQosProfile.depth),
            subscriberQosProfile);

        rclcpp::SubscriptionOptions subscriberQosOptions;
        subscriberQosOptions.event_callbacks.deadline_callback = std::bind(&TemplateNode::callbackReadQosDeadline, this, _1);
        subscriberQosOptions.event_callbacks.liveliness_callback = std::bind(&TemplateNode::callbackReadQosLiveliness, this, _1);
        subscriberQosOptions.event_callbacks.message_lost_callback = std::bind(&TemplateNode::callbackReadQosMessageLost, this, _1);

        subscriberQos = this->create_subscription<Bool>("topic_read_qos", subscriberQosObject, std::bind(&TemplateNode::callbackReadQos, this, _1), subscriberQosOptions);

        // Services give
        server = this->create_service<SetBool>(
            "service_give", std::bind(&TemplateNode::callbackGive, this, _1, _2));

        // Services take
        clientCallbackGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        client = this->create_client<SetBool>("service_take", rmw_qos_profile_services_default, clientCallbackGroup);

        // Wait for servers
        asyncWaitInitEnabled = true;
        asyncWaitInit = std::async(std::launch::async, std::bind(&TemplateNode::waitInit, this));
    }

    void abort()
    {
        asyncWaitInitEnabled = false;
    }

private:
    // Wait for servers
    void waitInit()
    {
        while (asyncWaitInitEnabled && !client->wait_for_service(std::chrono::seconds(1)))
        {
            RCLCPP_WARN(this->get_logger(), "Waiting for the server...");
        }

        if (asyncWaitInitEnabled)
        {
            // Timers
            timerCallbackGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            timerWrite = this->create_wall_timer(std::chrono::seconds(PERIOD_WRITE),
                                                 std::bind(&TemplateNode::write, this),
                                                 timerCallbackGroup);
            timerWriteQos = this->create_wall_timer(std::chrono::seconds(PERIOD_WRITE),
                                                    std::bind(&TemplateNode::writeQos, this),
                                                    timerCallbackGroup);
            timerTake = this->create_wall_timer(std::chrono::seconds(PERIOD_TAKE),
                                                std::bind(&TemplateNode::take, this),
                                                timerCallbackGroup);
            timerStateMachine = this->create_wall_timer(std::chrono::milliseconds(PERIOD_STATE_MACHINE_MS),
                                                        std::bind(&TemplateNode::stateMachine, this),
                                                        timerCallbackGroup);

            RCLCPP_INFO(this->get_logger(), "CPP version has been started");
        }
    }

    // Topics write
    void write()
    {
        RCLCPP_INFO(this->get_logger(), "write: msg.data = %d", ARG_VALUE);
        auto msg = Bool();
        msg.data = ARG_VALUE;
        publisher->publish(msg);
    }

    void writeQos()
    {
        RCLCPP_INFO(this->get_logger(), "writeQos: msg.data = %d", ARG_VALUE);
        auto msg = Bool();
        msg.data = ARG_VALUE;
        publisherQos->publish(msg);
    }

    void callbackWriteQosDeadline(rclcpp::QOSDeadlineOfferedInfo &info)
    {
        RCLCPP_INFO(this->get_logger(),
                    "callbackWriteQosDeadline: total_count = %d, total_count_change = %d",
                    info.total_count, info.total_count_change);
        timerWriteQos->cancel();
        timerWriteQos.reset();
        publisherQos.reset();
    }

    void callbackWriteQosLiveliness(rclcpp::QOSLivelinessLostInfo &info)
    {
        RCLCPP_INFO(this->get_logger(),
                    "callbackWriteQosLiveliness: total_count = %d, total_count_change = %d",
                    info.total_count, info.total_count_change);
    }

    // Topics read
    void callbackRead(const Bool::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "callbackRead: msg->data = %d", msg->data);
    }

    void callbackReadQos(const Bool::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "callbackReadQos: msg->data = %d", msg->data);
    }

    void callbackReadQosDeadline(rclcpp::QOSDeadlineRequestedInfo &info)
    {
        RCLCPP_INFO(this->get_logger(),
                    "callbackReadQosDeadline: total_count = %d, total_count_change = %d",
                    info.total_count, info.total_count_change);
        subscriberQos.reset();
    }

    void callbackReadQosLiveliness(rclcpp::QOSLivelinessChangedInfo &info)
    {
        RCLCPP_INFO(this->get_logger(),
                    "callbackReadQosLiveliness: alive_count = %d, alive_count_change = %d, not_alive_count = %d, not_alive_count_change=%d",
                    info.alive_count, info.alive_count_change, info.not_alive_count, info.not_alive_count_change);
    }

    void callbackReadQosMessageLost(rclcpp::QOSMessageLostInfo &info)
    {
        RCLCPP_INFO(this->get_logger(),
                    "callbackReadQosMessageLost: total_count = %zu, total_count_change = %zu",
                    info.total_count, info.total_count_change);
    }

    // Services give
    void callbackGive(const SetBool::Request::SharedPtr request,
                      const SetBool::Response::SharedPtr response)
    {
        RCLCPP_INFO(this->get_logger(), "callbackGive: request->data = %d", request->data);
        response->success = true;
        response->message = string_format("request->data = %d", request->data);
    }

    // Services take
    void take()
    {
        RCLCPP_INFO(this->get_logger(), "take: request->data = %d", ARG_VALUE);
        auto request = std::make_shared<SetBool::Request>();
        request->data = ARG_VALUE;
        if (client->service_is_ready())
        {
            auto future = client->async_send_request(request);
            try
            {
                auto response = future.get();
                if (!response->success)
                {
                    RCLCPP_WARN(this->get_logger(), "Server call not successful");
                }
                RCLCPP_INFO(this->get_logger(), response->message.c_str());
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(this->get_logger(), "Service call failed %s", e.what());
            }
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Server not ready");
        }
    }

    // Inner state machine
    void stateMachine()
    {
    }

    std::future<void> asyncWaitInit;
    std::atomic_bool asyncWaitInitEnabled;
    rclcpp::Publisher<Bool>::SharedPtr publisher, publisherQos;
    rclcpp::Subscription<Bool>::SharedPtr subscriber, subscriberQos;
    rclcpp::Service<SetBool>::SharedPtr server;
    rclcpp::CallbackGroup::SharedPtr clientCallbackGroup;
    rclcpp::Client<SetBool>::SharedPtr client;
    rclcpp::CallbackGroup::SharedPtr timerCallbackGroup;
    rclcpp::TimerBase::SharedPtr timerWrite, timerWriteQos, timerTake, timerStateMachine;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TemplateNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    RCLCPP_INFO(node->get_logger(), "Starting node, shut down with CTRL-C");
    executor.spin();
    RCLCPP_INFO(node->get_logger(), "Keyboard interrupt, shutting down");
    node->abort();
    rclcpp::shutdown();
    return 0;
}
