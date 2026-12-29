#include "cybership_thrusters/cybership_thrusters.hpp"

void ThrusterBase::f_start_watchdog()
{
    double timeout;
    m_node->get_parameter_or<double>("thrusters." + m_name + ".safety_timeout", timeout, m_safety_timeout.count());
    m_safety_timeout = std::chrono::duration<double>(timeout);
    m_last_cmd_time = Clock::now();
    m_watchdog_timer = m_node->create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&ThrusterBase::f_watchdog_check, this));
}

void ThrusterBase::f_command_arrived()
{
    m_last_cmd_time = Clock::now();
    m_has_command = true;
}

void ThrusterBase::f_watchdog_check()
{
    if (Clock::now() - m_last_cmd_time <= m_safety_timeout) {
        return;
    }
    if (m_has_command) {
        RCLCPP_WARN(m_node->get_logger(), "No command for thruster %s for %.1f s, stopping it",
            m_name.c_str(), m_safety_timeout.count());
        m_has_command = false;
    }
    // Repeated, so that the motor drivers get commands too
    f_publish_zero();
}

CybershipThruster::CybershipThruster() :
        rclcpp::Node("cybership_thruster",
        rclcpp::NodeOptions()
            .allow_undeclared_parameters(true)
            .automatically_declare_parameters_from_overrides(true))
{


}

void CybershipThruster::initialize()
{
    this->f_initialize();
}

void CybershipThruster::f_initialize()
{

    std::cout << "reading the parameters" << std::endl;
    std::map<std::string, rclcpp::Parameter> parameter_map;

    this->get_parameters("thrusters", parameter_map);
    std::set<std::string> thruster_names;
    for(auto & key_value : parameter_map){
        size_t pos = key_value.first.find('.');
        auto thruster_name = key_value.first.substr(0, pos);
        thruster_names.insert(thruster_name);
    }

    for(auto & thruster_name : thruster_names){
        // TODO: replace it with declare parameter

        std::string thruster_type;
        this->get_parameter_or<std::string>("thrusters." + thruster_name + ".type", thruster_type, std::string());

        std::cout << "thruster name: " << thruster_name << " type: " << thruster_type << std::endl;

        if(thruster_type == "vsp"){
            auto thruster = std::make_shared<VoithSchneider>(
                this->shared_from_this(), thruster_name);
            m_thrusters.push_back(thruster);
        }
        else if(thruster_type == "fixed"){
            auto thruster = std::make_shared<Fixed>(
                this->shared_from_this(), thruster_name);
            m_thrusters.push_back(thruster);
        }
        else if(thruster_type == "azimuth"){
            auto thruster = std::make_shared<Azimuth>(
                this->shared_from_this(), thruster_name);
            m_thrusters.push_back(thruster);
        }
        else{
            std::cerr << "Unknown thruster type: " << thruster_type << std::endl;
        }

    }

}

