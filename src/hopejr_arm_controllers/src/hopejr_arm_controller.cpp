#include "hopejr_arm_controllers/hopejr_arm_controller.hpp"

namespace hopejr_arm_controller {

HOPEJrArmController::HOPEJrArmController(): controller_interface::ControllerInterface() {}

controller_interface::CallbackReturn HOPEJrArmController::on_init() 
{
        // Initialize member variables
    joint_names_ = auto_declare<std::vector<std::string>>("joints", {});
    interface_name_ = auto_declare<std::string>("interface_name", "position");
    coefficient_ = auto_declare<double>("coefficient", 0.8);

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn HOPEJrArmController::on_configure(const rclcpp_lifecycle::State & previous_state)
{
        // Avoid unused variable compiler warning
    (void)previous_state;

        // Callback function
    auto callback = [this] (const FloatArray::SharedPtr msg) -> void
    {
        if (msg -> data.size() == joint_names_.size()){
            appCommand_.clear();
            for (auto cmd: msg->data) {
                appCommand_.push_back(cmd);
            }
        }
    };
    
        // initialize subscriber node
    command_subscriber_ = get_node() -> create_subscription<FloatArray>("/joints_command", 10, callback);

    return CallbackReturn::SUCCESS;
}


controller_interface::InterfaceConfiguration HOPEJrArmController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.reserve(joint_names_.size());
    for(auto joint_name: joint_names_) {
        config.names.push_back(joint_name + "/" + interface_name_);
    }
    return config;
}

controller_interface::InterfaceConfiguration HOPEJrArmController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.reserve(joint_names_.size());
    for(auto joint_name: joint_names_) {
        config.names.push_back(joint_name + "/" + interface_name_);
    }
    return config;
}

controller_interface::CallbackReturn HOPEJrArmController::on_activate(const rclcpp_lifecycle::State & previous_state)
{
        // Avoid unused variable compiler warning
    (void)previous_state;

    appCommand_.clear();

        // Initialize command interfaces with state interface values to avoid jumping
    for(int i = 0; i < (int)joint_names_.size(); i++) {
        appCommand_.push_back(state_interfaces_[i].get_optional().value());
    }

    return CallbackReturn::SUCCESS;
}

controller_interface::return_type HOPEJrArmController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
        // Avoid unused variable compiler warning
    (void)time;
    (void)period;

        // blends state with command with coefficient
    for(int i = 0; i < (int)joint_names_.size(); i++) {
        double state = state_interfaces_[i].get_optional().value();
        double cmd = appCommand_[i];
        double new_cmd = cmd * coefficient_ + state * (1 - coefficient_);
            // void avoids compiler warning (command_interfaces_ is accessed through backend)
        (void)command_interfaces_[i].set_value(new_cmd);
    }

    return controller_interface::return_type::OK;
}


}   // namespace hopejr_arm_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(hopejr_arm_controller::HOPEJrArmController, controller_interface::ControllerInterface)