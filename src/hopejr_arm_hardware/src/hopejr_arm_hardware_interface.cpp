#include "hopejr_arm_hardware/hopejr_arm_hardware_interface.hpp"
#include <numbers>

double round_to_point2(double x);
double clamp(double v, double lo, double hi);
namespace  hopejr_arm_hardware {

    hardware_interface::CallbackReturn HOPEJrArmHardwareInterface::on_init(const hardware_interface::HardwareInfo & info)
    {
            //initialize the base class with info (urdf, state/command interfaces etc.), return result
        if(hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
        {
            return hardware_interface::CallbackReturn::ERROR;
        }

            //info_ is a private attrubute of base class. copy info there
        info_ = info;

            //set servo ID variables
        SHOULDER_PITCH_ID_ = 2;
        SHOULDER_ROLL_ID_ = 3;
        ELBOW_YAW_ID_ = 4;
        ELBOW_PITCH_ID_ = 5;
        WRIST_ROLL_ID_ = 6;
        WRIST_PITCH_ID_ = 7;
        WRIST_YAW_ID_ = 8;

        THUMB_ROTATION_ID_ = 10;
        THUMB_FLEX_1_ID_ = 11;
        THUMB_FLEX_2_ID_ = 12;
        THUMB_FLEX_3_ID_ = 13;
        
        FINGER1_MCP_LEFT_ID_ = 14;
        FINGER1_MCP_RIGHT_ID_ = 15;
        FINGER1_FLEX_2_ID_ = 16;
        FINGER2_MCP_LEFT_ID_ = 17;
        FINGER2_MCP_RIGHT_ID_ = 18;
        FINGER2_FLEX_2_ID_ = 19;
        FINGER3_MCP_LEFT_ID_ = 20;
        FINGER3_MCP_RIGHT_ID_ = 21;
        FINGER3_FLEX_2_ID_ = 22;
        FINGER4_MCP_LEFT_ID_ = 23;
        FINGER4_MCP_RIGHT_ID_ = 24;
        FINGER4_FLEX_2_ID_ = 25;

        //  relaxed positions in steps
        
        SHOULDER_PITCH_NEUTRAL_ = 2160;
        SHOULDER_ROLL_NEUTRAL_ = 2630;
        ELBOW_YAW_NEUTRAL_ = 2260;
        ELBOW_PITCH_NEUTRAL_ = 2120;
        WRIST_ROLL_NEUTRAL_ = 600;
        WRIST_PITCH_NEUTRAL_ = 2048;
        WRIST_YAW_NEUTRAL_ = 2048;
        
        THUMB_ROTATION_NEUTRAL_ = 600;
        THUMB_FLEX_1_NEUTRAL_ = 800;
        THUMB_FLEX_2_NEUTRAL_ = 750;
        THUMB_FLEX_3_NEUTRAL_ = 750;

        FINGER1_MCP_LEFT_NEUTRAL_ = 650;
        FINGER1_MCP_RIGHT_NEUTRAL_ = 350;
        FINGER1_FLEX_2_NEUTRAL_ = 350;

        FINGER2_MCP_LEFT_NEUTRAL_ = 450;
        FINGER2_MCP_RIGHT_NEUTRAL_= 280;
        FINGER2_FLEX_2_NEUTRAL_ = 350;

        FINGER3_MCP_LEFT_NEUTRAL_ = 850;
        FINGER3_MCP_RIGHT_NEUTRAL_ = 125;
        FINGER3_FLEX_2_NEUTRAL_ = 400;

        FINGER4_MCP_LEFT_NEUTRAL_ = 825;
        FINGER4_MCP_RIGHT_NEUTRAL_ = 130;
        FINGER4_FLEX_2_NEUTRAL_ = 50;

        // joint transformations in steps
        SHOULDER_PITCH_FACTOR_HI_ = 1024;
        SHOULDER_PITCH_FACTOR_LO_ = 512;
        SHOULDER_ROLL_FACTOR_ = 1024;
        ELBOW_YAW_FACTOR_ = 700;
        ELBOW_PITCH_FACTOR_ = 1024;
        WRIST_ROLL_FACTOR_HI_ = 1400;
        WRIST_ROLL_FACTOR_LO_ = 400;
        WRIST_PITCH_FACTOR_ = 130;
        WRIST_YAW_FACTOR_ = 390;

        THUMB_ROTATION_FACTOR_ = 250;
        THUMB_FLEX_1_FACTOR_ = -100;
        THUMB_FLEX_2_FACTOR_ = -300;
        THUMB_FLEX_3_FACTOR_ = -300;

        FINGER1_MCP_LEFT_FACTOR_ = -350;
        FINGER1_MCP_RIGHT_FACTOR_ = 440;
        FINGER1_FLEX_2_FACTOR_ = 300;

        FINGER2_MCP_LEFT_FACTOR_ = -300;
        FINGER2_MCP_RIGHT_FACTOR_ = 415;
        FINGER2_FLEX_2_FACTOR_ = 300;

        FINGER3_MCP_LEFT_FACTOR_ = -275;
        FINGER3_MCP_RIGHT_FACTOR_ = 300;
        FINGER3_FLEX_2_FACTOR_ = 300;

        FINGER4_MCP_LEFT_FACTOR_ = -225;
        FINGER4_MCP_RIGHT_FACTOR_ = 275;
        FINGER4_FLEX_2_FACTOR_ = 300;

            //set port
        port_ = "/dev/ttyUSB0";

            //construct driver objects
        scscl_driver_ = std::make_shared<SCSCLDriver>(port_);
        sms_sts_driver_ = std::make_shared<SMSSTSDriver>(port_);

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn HOPEJrArmHardwareInterface::on_configure(const rclcpp_lifecycle::State & previous_state)
    {
            //avoids unused variable warning
        (void)previous_state;

            //initialize port connection for drivers, return result
        if(scscl_driver_->init() != 0 || sms_sts_driver_->init() != 0)
        {
            return hardware_interface::CallbackReturn::ERROR;
        }
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn HOPEJrArmHardwareInterface::on_activate(const rclcpp_lifecycle::State & previous_state)
    {
            //avoid unused variable warning
        (void)previous_state;

               //read position in terms of steps
        thumb_rotation_pos_step_ = scscl_driver_->get_position_step(THUMB_ROTATION_ID_);
        thumb_flex_1_pos_step_ = scscl_driver_->get_position_step(THUMB_FLEX_1_ID_);
        thumb_flex_2_pos_step_ = scscl_driver_->get_position_step(THUMB_FLEX_2_ID_);
        thumb_flex_3_pos_step_ = scscl_driver_->get_position_step(THUMB_FLEX_3_ID_);
        
        finger1_mcp_left_pos_step_ = scscl_driver_->get_position_step(FINGER1_MCP_LEFT_ID_);
        finger1_flex_2_pos_step_ = scscl_driver_->get_position_step(FINGER1_FLEX_2_ID_);
        finger2_mcp_left_pos_step_ = scscl_driver_->get_position_step(FINGER2_MCP_LEFT_ID_);
        finger2_flex_2_pos_step_ = scscl_driver_->get_position_step(FINGER2_FLEX_2_ID_);
        finger3_mcp_left_pos_step_ = scscl_driver_->get_position_step(FINGER3_MCP_LEFT_ID_);
        finger3_flex_2_pos_step_ = scscl_driver_->get_position_step(FINGER3_FLEX_2_ID_);
        finger4_mcp_left_pos_step_ = scscl_driver_->get_position_step(FINGER4_MCP_LEFT_ID_);
        finger4_flex_2_pos_step_ = scscl_driver_->get_position_step(FINGER4_FLEX_2_ID_);

        shoulder_pitch_pos_step_ = sms_sts_driver_->get_position_step(SHOULDER_PITCH_ID_);
        shoulder_roll_pos_step_ = sms_sts_driver_->get_position_step(SHOULDER_ROLL_ID_);
        elbow_yaw_pos_step_ = sms_sts_driver_->get_position_step(ELBOW_YAW_ID_);
        elbow_pitch_pos_step_ = sms_sts_driver_->get_position_step(ELBOW_PITCH_ID_);
        wrist_roll_pos_step_ = sms_sts_driver_->get_position_step(WRIST_ROLL_ID_);
        wrist_yaw_pos_step_ = sms_sts_driver_->get_position_step(WRIST_YAW_ID_);
        wrist_pitch_pos_step_ = sms_sts_driver_->get_position_step(WRIST_PITCH_ID_);


            //convert steps position to radians

                // FINGER FLEX
        finger1_flex_1_pos_rad_ = (finger1_mcp_left_pos_step_ - FINGER1_MCP_LEFT_NEUTRAL_) * PI/(FINGER1_MCP_LEFT_FACTOR_*2) ;
        finger2_flex_1_pos_rad_ = (finger2_mcp_left_pos_step_ - FINGER2_MCP_LEFT_NEUTRAL_) * PI/(FINGER2_MCP_LEFT_FACTOR_*2) ;
        finger3_flex_1_pos_rad_ = (finger3_mcp_left_pos_step_ - FINGER3_MCP_LEFT_NEUTRAL_) * PI/(FINGER3_MCP_LEFT_FACTOR_*2) ;
        finger4_flex_1_pos_rad_ = (finger4_mcp_left_pos_step_ - FINGER4_MCP_LEFT_NEUTRAL_) * PI/(FINGER4_MCP_LEFT_FACTOR_*2) ;

        finger1_flex_2_pos_rad_ = (finger1_flex_2_pos_step_ - FINGER1_FLEX_2_NEUTRAL_) * PI/(FINGER1_FLEX_2_FACTOR_*4) ;
        finger2_flex_2_pos_rad_ = (finger2_flex_2_pos_step_ - FINGER2_FLEX_2_NEUTRAL_) * PI/(FINGER2_FLEX_2_FACTOR_*4) ;
        finger3_flex_2_pos_rad_ = (finger3_flex_2_pos_step_ - FINGER3_FLEX_2_NEUTRAL_) * PI/(FINGER3_FLEX_2_FACTOR_*4) ;
        finger4_flex_2_pos_rad_ = (finger4_flex_2_pos_step_ - FINGER4_FLEX_2_NEUTRAL_) * PI/(FINGER4_FLEX_2_FACTOR_*4) ;

        thumb_flex_1_pos_rad_ = (thumb_flex_1_pos_step_ - THUMB_FLEX_1_NEUTRAL_) * PI/(THUMB_FLEX_1_FACTOR_*4) ;
        thumb_flex_2_pos_rad_ = (thumb_flex_2_pos_step_ - THUMB_FLEX_2_NEUTRAL_) * PI/(THUMB_FLEX_3_FACTOR_*4) ;
        thumb_flex_3_pos_rad_ = (thumb_flex_3_pos_step_ - THUMB_FLEX_3_NEUTRAL_) * PI/(THUMB_FLEX_3_FACTOR_*4) ;

                //ROTATIONS
        thumb_rotation_pos_rad_ = (thumb_rotation_pos_step_ - THUMB_ROTATION_NEUTRAL_) / RAD_TO_SCS_POSITION;

        shoulder_pitch_pos_rad_ = (shoulder_pitch_pos_step_ - SHOULDER_PITCH_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        shoulder_roll_pos_rad_ = (shoulder_roll_pos_step_ - SHOULDER_ROLL_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        elbow_yaw_pos_rad_ = (elbow_yaw_pos_step_ - ELBOW_YAW_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        elbow_pitch_pos_rad_ = (elbow_pitch_pos_step_ - ELBOW_PITCH_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        wrist_roll_pos_rad_ = (wrist_roll_pos_step_ - WRIST_ROLL_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        wrist_yaw_pos_rad_ = (wrist_yaw_pos_step_ - WRIST_YAW_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        wrist_pitch_pos_rad_ = (wrist_pitch_pos_step_ - WRIST_PITCH_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;

            //set current states to radian position
        set_state("thumb_flex_1/position", round_to_point2(thumb_flex_1_pos_rad_));
        set_state("thumb_flex_2/position", round_to_point2(thumb_flex_2_pos_rad_));
        set_state("thumb_flex_3/position", round_to_point2(thumb_flex_3_pos_rad_));

        set_state("finger1_flex_1/position", round_to_point2(finger1_flex_1_pos_rad_));
        set_state("finger2_flex_1/position", round_to_point2(finger2_flex_1_pos_rad_));
        set_state("finger3_flex_1/position", round_to_point2(finger3_flex_1_pos_rad_));
        set_state("finger4_flex_1/position", round_to_point2(finger4_flex_1_pos_rad_));
        set_state("finger1_flex_2/position", round_to_point2(finger1_flex_2_pos_rad_));
        set_state("finger2_flex_2/position", round_to_point2(finger2_flex_2_pos_rad_));
        set_state("finger3_flex_2/position", round_to_point2(finger3_flex_2_pos_rad_));
        set_state("finger4_flex_2/position", round_to_point2(finger4_flex_2_pos_rad_));
        
        set_state("finger1_wave/position", 0.0);
        set_state("finger2_wave/position", 0.0);
        set_state("finger3_wave/position", 0.0);
        set_state("finger4_wave/position", 0.0);

        set_state("thumb_rotation/position", thumb_rotation_pos_rad_);

        set_state("shoulder_pitch/position", shoulder_pitch_pos_rad_);
        set_state("shoulder_roll/position", shoulder_roll_pos_rad_);
        set_state("elbow_yaw/position", elbow_yaw_pos_rad_);
        set_state("elbow_pitch/position", elbow_pitch_pos_rad_);
        set_state("wrist_roll/position", wrist_roll_pos_rad_);
        set_state("wrist_yaw/position", wrist_yaw_pos_rad_);
        set_state("wrist_pitch/position", wrist_pitch_pos_rad_);

            //set intial command to current state
        set_command("thumb_rotation/position", get_state("thumb_rotation/position"));
        set_command("thumb_flex_1/position", get_state("thumb_flex_1/position"));
        set_command("thumb_flex_2/position", get_state("thumb_flex_2/position"));
        set_command("thumb_flex_3/position", get_state("thumb_flex_3/position"));
        set_command("finger1_flex_1/position", get_state("finger1_flex_1/position"));
        set_command("finger2_flex_1/position", get_state("finger2_flex_1/position"));
        set_command("finger3_flex_1/position", get_state("finger3_flex_1/position"));
        set_command("finger4_flex_1/position", get_state("finger4_flex_1/position"));
        set_command("finger1_flex_2/position", get_state("finger1_flex_2/position"));
        set_command("finger2_flex_2/position", get_state("finger2_flex_2/position"));
        set_command("finger3_flex_2/position", get_state("finger3_flex_2/position"));
        set_command("finger4_flex_2/position", get_state("finger4_flex_2/position"));
        set_command("finger1_wave/position", get_state("finger1_wave/position"));
        set_command("finger2_wave/position", get_state("finger2_wave/position"));
        set_command("finger3_wave/position", get_state("finger3_wave/position"));
        set_command("finger4_wave/position", get_state("finger4_wave/position"));
        set_command("shoulder_pitch/position", get_state("shoulder_pitch/position"));
        set_command("shoulder_roll/position", get_state("shoulder_roll/position"));
        set_command("elbow_yaw/position", get_state("elbow_yaw/position"));
        set_command("elbow_pitch/position", get_state("elbow_pitch/position"));
        set_command("wrist_pitch/position", get_state("wrist_pitch/position"));
        set_command("wrist_yaw/position", get_state("wrist_yaw/position"));
        set_command("wrist_roll/position", get_state("wrist_roll/position"));

            //functions to enable/disable torque on each actuator
        /* 
        sms_sts_driver_->enable_torque(SHOULDER_PITCH_ID_,TORQUE_OFF);
        sms_sts_driver_->enable_torque(SHOULDER_ROLL_ID_,TORQUE_OFF);
        sms_sts_driver_->enable_torque(ELBOW_YAW_ID_,TORQUE_OFF);
        sms_sts_driver_->enable_torque(ELBOW_PITCH_ID_,TORQUE_OFF);
        sms_sts_driver_->enable_torque(WRIST_ROLL_ID_,TORQUE_OFF);
        sms_sts_driver_->enable_torque(WRIST_YAW_ID_,TORQUE_OFF);
        sms_sts_driver_->enable_torque(WRIST_PITCH_ID_,TORQUE_OFF);
        */
        
        return hardware_interface::CallbackReturn::SUCCESS;
    }
    
    hardware_interface::return_type HOPEJrArmHardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration & period)
    {
            //avoid unused variable warning
        (void)time;
        (void)period;

            //read position in terms of steps
        thumb_rotation_pos_step_ = scscl_driver_->get_position_step(THUMB_ROTATION_ID_);
        thumb_flex_1_pos_step_ = scscl_driver_->get_position_step(THUMB_FLEX_1_ID_);
        thumb_flex_2_pos_step_ = scscl_driver_->get_position_step(THUMB_FLEX_2_ID_);
        thumb_flex_3_pos_step_ = scscl_driver_->get_position_step(THUMB_FLEX_3_ID_);
        
        finger1_mcp_left_pos_step_ = scscl_driver_->get_position_step(FINGER1_MCP_LEFT_ID_);
        finger1_flex_2_pos_step_ = scscl_driver_->get_position_step(FINGER1_FLEX_2_ID_);
        finger2_mcp_left_pos_step_ = scscl_driver_->get_position_step(FINGER2_MCP_LEFT_ID_);
        finger2_flex_2_pos_step_ = scscl_driver_->get_position_step(FINGER2_FLEX_2_ID_);
        finger3_mcp_left_pos_step_ = scscl_driver_->get_position_step(FINGER3_MCP_LEFT_ID_);
        finger3_flex_2_pos_step_ = scscl_driver_->get_position_step(FINGER3_FLEX_2_ID_);
        finger4_mcp_left_pos_step_ = scscl_driver_->get_position_step(FINGER4_MCP_LEFT_ID_);
        finger4_flex_2_pos_step_ = scscl_driver_->get_position_step(FINGER4_FLEX_2_ID_);

        shoulder_pitch_pos_step_ = sms_sts_driver_->get_position_step(SHOULDER_PITCH_ID_);
        shoulder_roll_pos_step_ = sms_sts_driver_->get_position_step(SHOULDER_ROLL_ID_);
        elbow_yaw_pos_step_ = sms_sts_driver_->get_position_step(ELBOW_YAW_ID_);
        elbow_pitch_pos_step_ = sms_sts_driver_->get_position_step(ELBOW_PITCH_ID_);
        wrist_roll_pos_step_ = sms_sts_driver_->get_position_step(WRIST_ROLL_ID_);
        wrist_yaw_pos_step_ = sms_sts_driver_->get_position_step(WRIST_YAW_ID_);
        wrist_pitch_pos_step_ = sms_sts_driver_->get_position_step(WRIST_PITCH_ID_);


            //convert steps position to radians

                // FINGER FLEX
        finger1_flex_1_pos_rad_ = (finger1_mcp_left_pos_step_ - FINGER1_MCP_LEFT_NEUTRAL_) * PI/(FINGER1_MCP_LEFT_FACTOR_*2) ;
        finger2_flex_1_pos_rad_ = (finger2_mcp_left_pos_step_ - FINGER2_MCP_LEFT_NEUTRAL_) * PI/(FINGER2_MCP_LEFT_FACTOR_*2) ;
        finger3_flex_1_pos_rad_ = (finger3_mcp_left_pos_step_ - FINGER3_MCP_LEFT_NEUTRAL_) * PI/(FINGER3_MCP_LEFT_FACTOR_*2) ;
        finger4_flex_1_pos_rad_ = (finger4_mcp_left_pos_step_ - FINGER4_MCP_LEFT_NEUTRAL_) * PI/(FINGER4_MCP_LEFT_FACTOR_*2) ;

        finger1_flex_2_pos_rad_ = (finger1_flex_2_pos_step_ - FINGER1_FLEX_2_NEUTRAL_) * PI/(FINGER1_FLEX_2_FACTOR_*4) ;
        finger2_flex_2_pos_rad_ = (finger2_flex_2_pos_step_ - FINGER2_FLEX_2_NEUTRAL_) * PI/(FINGER2_FLEX_2_FACTOR_*4) ;
        finger3_flex_2_pos_rad_ = (finger3_flex_2_pos_step_ - FINGER3_FLEX_2_NEUTRAL_) * PI/(FINGER3_FLEX_2_FACTOR_*4) ;
        finger4_flex_2_pos_rad_ = (finger4_flex_2_pos_step_ - FINGER4_FLEX_2_NEUTRAL_) * PI/(FINGER4_FLEX_2_FACTOR_*4) ;

        thumb_flex_1_pos_rad_ = (thumb_flex_1_pos_step_ - THUMB_FLEX_1_NEUTRAL_) * PI/(THUMB_FLEX_1_FACTOR_*4) ;
        thumb_flex_2_pos_rad_ = (thumb_flex_2_pos_step_ - THUMB_FLEX_2_NEUTRAL_) * PI/(THUMB_FLEX_3_FACTOR_*4) ;
        thumb_flex_3_pos_rad_ = (thumb_flex_3_pos_step_ - THUMB_FLEX_3_NEUTRAL_) * PI/(THUMB_FLEX_3_FACTOR_*4) ;

                //ROTATIONS
        thumb_rotation_pos_rad_ = (thumb_rotation_pos_step_ - THUMB_ROTATION_NEUTRAL_) / RAD_TO_SCS_POSITION;

        shoulder_pitch_pos_rad_ = (shoulder_pitch_pos_step_ - SHOULDER_PITCH_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        shoulder_roll_pos_rad_ = (shoulder_roll_pos_step_ - SHOULDER_ROLL_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        elbow_yaw_pos_rad_ = (elbow_yaw_pos_step_ - ELBOW_YAW_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        elbow_pitch_pos_rad_ = (elbow_pitch_pos_step_ - ELBOW_PITCH_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        wrist_roll_pos_rad_ = (wrist_roll_pos_step_ - WRIST_ROLL_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        wrist_yaw_pos_rad_ = (wrist_yaw_pos_step_ - WRIST_YAW_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;
        wrist_pitch_pos_rad_ = (wrist_pitch_pos_step_ - WRIST_PITCH_NEUTRAL_) / RAD_TO_SMS_STS_POSITION;


            //set current states to radian position
        set_state("thumb_flex_1/position", round_to_point2(thumb_flex_1_pos_rad_));
        set_state("thumb_flex_2/position", round_to_point2(thumb_flex_2_pos_rad_));
        set_state("thumb_flex_3/position", round_to_point2(thumb_flex_3_pos_rad_));

        set_state("finger1_flex_1/position", round_to_point2(finger1_flex_1_pos_rad_));
        set_state("finger2_flex_1/position", round_to_point2(finger2_flex_1_pos_rad_));
        set_state("finger3_flex_1/position", round_to_point2(finger3_flex_1_pos_rad_));
        set_state("finger4_flex_1/position", round_to_point2(finger4_flex_1_pos_rad_));
        set_state("finger1_flex_2/position", round_to_point2(finger1_flex_2_pos_rad_));
        set_state("finger2_flex_2/position", round_to_point2(finger2_flex_2_pos_rad_));
        set_state("finger3_flex_2/position", round_to_point2(finger3_flex_2_pos_rad_));
        set_state("finger4_flex_2/position", round_to_point2(finger4_flex_2_pos_rad_));
        
        set_state("finger1_wave/position", 0.0);
        set_state("finger2_wave/position", 0.0);
        set_state("finger3_wave/position", 0.0);
        set_state("finger4_wave/position", 0.0);
        
        set_state("thumb_rotation/position", thumb_rotation_pos_rad_);

        set_state("shoulder_pitch/position", shoulder_pitch_pos_rad_);
        set_state("shoulder_roll/position", shoulder_roll_pos_rad_);
        set_state("elbow_yaw/position", elbow_yaw_pos_rad_);
        set_state("elbow_pitch/position", elbow_pitch_pos_rad_);
        set_state("wrist_roll/position", wrist_roll_pos_rad_);
        set_state("wrist_yaw/position", wrist_yaw_pos_rad_);
        set_state("wrist_pitch/position", wrist_pitch_pos_rad_);

        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type HOPEJrArmHardwareInterface::write(const rclcpp::Time & time, const rclcpp::Duration & period)
    {
            //avoid unused variable warning
        (void)time;
        (void)period;

            // get, round command from controller
        thumb_rotation_pos_command_ =get_command("thumb_rotation/position");
        thumb_flex_1_pos_command_ = round_to_point2(get_command("thumb_flex_1/position"));
        thumb_flex_2_pos_command_ = round_to_point2(get_command("thumb_flex_2/position"));
        thumb_flex_3_pos_command_ = round_to_point2(get_command("thumb_flex_3/position"));

        finger1_flex_1_pos_command_ = round_to_point2(get_command("finger1_flex_1/position"));
        finger2_flex_1_pos_command_ = round_to_point2(get_command("finger2_flex_1/position"));
        finger3_flex_1_pos_command_ = round_to_point2(get_command("finger3_flex_1/position"));
        finger4_flex_1_pos_command_ = round_to_point2(get_command("finger4_flex_1/position"));

        finger1_flex_2_pos_command_ = round_to_point2(get_command("finger1_flex_2/position"));
        finger2_flex_2_pos_command_ = round_to_point2(get_command("finger2_flex_2/position"));
        finger3_flex_2_pos_command_ = round_to_point2(get_command("finger3_flex_2/position"));
        finger4_flex_2_pos_command_ = round_to_point2(get_command("finger4_flex_2/position"));

        shoulder_pitch_pos_command_ = get_command("shoulder_pitch/position");
        shoulder_roll_pos_command_ = get_command("shoulder_roll/position");
        elbow_yaw_pos_command_ = get_command("elbow_yaw/position");
        elbow_pitch_pos_command_ = get_command("elbow_pitch/position");
        wrist_roll_pos_command_ = get_command("wrist_roll/position");
        wrist_yaw_pos_command_ = get_command("wrist_yaw/position");
        wrist_pitch_pos_command_ = get_command("wrist_pitch/position");

            //convert from radians to steps
        thumb_flex_1_pos_step_ = THUMB_FLEX_1_NEUTRAL_ + thumb_flex_1_pos_command_*4/PI*THUMB_FLEX_1_FACTOR_;
        thumb_flex_2_pos_step_ = THUMB_FLEX_2_NEUTRAL_ + thumb_flex_2_pos_command_*4/PI*THUMB_FLEX_2_FACTOR_;
        thumb_flex_3_pos_step_ = THUMB_FLEX_3_NEUTRAL_ + thumb_flex_3_pos_command_*4/PI*THUMB_FLEX_3_FACTOR_;

        finger1_mcp_left_pos_step_ = FINGER1_MCP_LEFT_NEUTRAL_ + finger1_flex_1_pos_command_*2/PI*FINGER1_MCP_LEFT_FACTOR_;
        finger1_mcp_right_pos_step_ = FINGER1_MCP_RIGHT_NEUTRAL_ + finger1_flex_1_pos_command_*2/PI*FINGER1_MCP_RIGHT_FACTOR_;
        finger1_flex_2_pos_step_ = FINGER1_FLEX_2_NEUTRAL_ + finger1_flex_2_pos_command_*4/PI*FINGER1_FLEX_2_FACTOR_;

        finger2_mcp_left_pos_step_ = FINGER2_MCP_LEFT_NEUTRAL_ + finger2_flex_1_pos_command_*2/PI*FINGER2_MCP_LEFT_FACTOR_;
        finger2_mcp_right_pos_step_ = FINGER2_MCP_RIGHT_NEUTRAL_ + finger2_flex_1_pos_command_*2/PI*FINGER2_MCP_RIGHT_FACTOR_;
        finger2_flex_2_pos_step_ = FINGER2_FLEX_2_NEUTRAL_ + finger2_flex_2_pos_command_*4/PI*FINGER2_FLEX_2_FACTOR_;

        finger3_mcp_left_pos_step_ = FINGER3_MCP_LEFT_NEUTRAL_ + finger3_flex_1_pos_command_*2/PI*FINGER3_MCP_LEFT_FACTOR_;
        finger3_mcp_right_pos_step_ = FINGER3_MCP_RIGHT_NEUTRAL_ + finger3_flex_1_pos_command_*2/PI*FINGER3_MCP_RIGHT_FACTOR_;
        finger3_flex_2_pos_step_ = FINGER3_FLEX_2_NEUTRAL_ + finger3_flex_2_pos_command_*4/PI*FINGER3_FLEX_2_FACTOR_;

        finger4_mcp_left_pos_step_ = FINGER4_MCP_LEFT_NEUTRAL_ + finger4_flex_1_pos_command_*2/PI*FINGER4_MCP_LEFT_FACTOR_;
        finger4_mcp_right_pos_step_ = FINGER4_MCP_RIGHT_NEUTRAL_ + finger4_flex_1_pos_command_*2/PI*FINGER4_MCP_RIGHT_FACTOR_;
        finger4_flex_2_pos_step_ = FINGER4_FLEX_2_NEUTRAL_ + finger4_flex_2_pos_command_*4/PI*FINGER4_FLEX_2_FACTOR_;

        thumb_rotation_pos_step_ = thumb_rotation_pos_command_ * RAD_TO_SCS_POSITION + THUMB_ROTATION_NEUTRAL_;

        shoulder_pitch_pos_step_ = shoulder_pitch_pos_command_ * RAD_TO_SMS_STS_POSITION + SHOULDER_PITCH_NEUTRAL_;
        shoulder_roll_pos_step_ = shoulder_roll_pos_command_ * RAD_TO_SMS_STS_POSITION + SHOULDER_ROLL_NEUTRAL_;
        elbow_yaw_pos_step_ = elbow_yaw_pos_command_ * RAD_TO_SMS_STS_POSITION + ELBOW_YAW_NEUTRAL_;
        elbow_pitch_pos_step_ = elbow_pitch_pos_command_ * RAD_TO_SMS_STS_POSITION + ELBOW_PITCH_NEUTRAL_;
        wrist_roll_pos_step_ = wrist_roll_pos_command_ * RAD_TO_SMS_STS_POSITION + WRIST_ROLL_NEUTRAL_;
        wrist_yaw_pos_step_ = wrist_yaw_pos_command_ * RAD_TO_SMS_STS_POSITION + WRIST_YAW_NEUTRAL_;
        wrist_pitch_pos_step_ = wrist_pitch_pos_command_ * RAD_TO_SMS_STS_POSITION + WRIST_PITCH_NEUTRAL_;

            //check bounds for safety
        shoulder_pitch_pos_step_ = clamp(shoulder_pitch_pos_step_, SHOULDER_PITCH_NEUTRAL_ - SHOULDER_PITCH_FACTOR_LO_, SHOULDER_PITCH_NEUTRAL_ + SHOULDER_PITCH_FACTOR_HI_);
        shoulder_roll_pos_step_ = clamp(shoulder_roll_pos_step_, SHOULDER_ROLL_NEUTRAL_ , SHOULDER_ROLL_NEUTRAL_ + SHOULDER_ROLL_FACTOR_);
        elbow_yaw_pos_step_ = clamp(elbow_yaw_pos_step_, ELBOW_YAW_NEUTRAL_ - ELBOW_YAW_FACTOR_, ELBOW_YAW_NEUTRAL_ + ELBOW_YAW_FACTOR_);
        elbow_pitch_pos_step_ = clamp(elbow_pitch_pos_step_, ELBOW_PITCH_NEUTRAL_, ELBOW_PITCH_NEUTRAL_ + ELBOW_PITCH_FACTOR_);
        wrist_roll_pos_step_ = clamp(wrist_roll_pos_step_, WRIST_ROLL_NEUTRAL_ - WRIST_ROLL_FACTOR_LO_, WRIST_ROLL_NEUTRAL_ + WRIST_ROLL_FACTOR_HI_);
        wrist_yaw_pos_step_ = clamp(wrist_yaw_pos_step_, WRIST_YAW_NEUTRAL_ - WRIST_YAW_FACTOR_, WRIST_YAW_NEUTRAL_ + WRIST_YAW_FACTOR_);
        wrist_pitch_pos_step_ = clamp(wrist_pitch_pos_step_, WRIST_PITCH_NEUTRAL_ - WRIST_PITCH_FACTOR_, WRIST_PITCH_NEUTRAL_ + WRIST_PITCH_FACTOR_);
        thumb_rotation_pos_step_ = clamp(thumb_rotation_pos_step_, THUMB_ROTATION_NEUTRAL_ - THUMB_ROTATION_FACTOR_, THUMB_ROTATION_NEUTRAL_ + THUMB_ROTATION_FACTOR_);
        thumb_flex_1_pos_step_ = clamp(thumb_flex_1_pos_step_, THUMB_FLEX_1_NEUTRAL_ + THUMB_FLEX_1_FACTOR_, THUMB_FLEX_1_NEUTRAL_);
        thumb_flex_2_pos_step_ = clamp(thumb_flex_2_pos_step_, THUMB_FLEX_2_NEUTRAL_ + THUMB_FLEX_2_FACTOR_, THUMB_FLEX_2_NEUTRAL_);
        thumb_flex_3_pos_step_ = clamp(thumb_flex_3_pos_step_, THUMB_FLEX_3_NEUTRAL_ + THUMB_FLEX_3_FACTOR_, THUMB_FLEX_3_NEUTRAL_);
        finger1_mcp_left_pos_step_ = clamp(finger1_mcp_left_pos_step_,FINGER1_MCP_LEFT_NEUTRAL_ + FINGER1_MCP_LEFT_FACTOR_,FINGER1_MCP_LEFT_NEUTRAL_);
        finger1_mcp_right_pos_step_ = clamp(finger1_mcp_right_pos_step_,FINGER1_MCP_RIGHT_NEUTRAL_,FINGER1_MCP_RIGHT_NEUTRAL_ + FINGER1_MCP_RIGHT_FACTOR_);
        finger1_flex_2_pos_step_ = clamp(finger1_flex_2_pos_step_,FINGER1_FLEX_2_NEUTRAL_,FINGER1_FLEX_2_NEUTRAL_ + FINGER1_FLEX_2_FACTOR_);                
        finger2_mcp_left_pos_step_ = clamp(finger2_mcp_left_pos_step_,FINGER2_MCP_LEFT_NEUTRAL_ + FINGER2_MCP_LEFT_FACTOR_,FINGER2_MCP_LEFT_NEUTRAL_);
        finger2_mcp_right_pos_step_ = clamp(finger2_mcp_right_pos_step_,FINGER2_MCP_RIGHT_NEUTRAL_,FINGER2_MCP_RIGHT_NEUTRAL_ + FINGER2_MCP_RIGHT_FACTOR_);
        finger2_flex_2_pos_step_ = clamp(finger2_flex_2_pos_step_,FINGER2_FLEX_2_NEUTRAL_,FINGER2_FLEX_2_NEUTRAL_ + FINGER2_FLEX_2_FACTOR_);       
        finger3_mcp_left_pos_step_ = clamp(finger3_mcp_left_pos_step_,FINGER3_MCP_LEFT_NEUTRAL_ + FINGER3_MCP_LEFT_FACTOR_,FINGER3_MCP_LEFT_NEUTRAL_);
        finger3_mcp_right_pos_step_ = clamp(finger3_mcp_right_pos_step_,FINGER3_MCP_RIGHT_NEUTRAL_,FINGER3_MCP_RIGHT_NEUTRAL_ + FINGER3_MCP_RIGHT_FACTOR_);
        finger3_flex_2_pos_step_ = clamp(finger3_flex_2_pos_step_,FINGER3_FLEX_2_NEUTRAL_,FINGER3_FLEX_2_NEUTRAL_ + FINGER3_FLEX_2_FACTOR_);       
        finger4_mcp_left_pos_step_ = clamp(finger4_mcp_left_pos_step_,FINGER4_MCP_LEFT_NEUTRAL_ + FINGER4_MCP_LEFT_FACTOR_,FINGER4_MCP_LEFT_NEUTRAL_);
        finger4_mcp_right_pos_step_ = clamp(finger4_mcp_right_pos_step_, FINGER4_MCP_RIGHT_NEUTRAL_,FINGER4_MCP_RIGHT_NEUTRAL_ + FINGER4_MCP_RIGHT_FACTOR_);
        finger4_flex_2_pos_step_ = clamp(finger4_flex_2_pos_step_,FINGER4_FLEX_2_NEUTRAL_,FINGER4_FLEX_2_NEUTRAL_ + FINGER4_FLEX_2_FACTOR_);       

            //send next data from controller through driver functions to actuators
        /* */
        scscl_driver_-> set_position_step(THUMB_ROTATION_ID_, thumb_rotation_pos_step_);
        scscl_driver_-> set_position_step(THUMB_FLEX_1_ID_, thumb_flex_1_pos_step_);
        scscl_driver_-> set_position_step(THUMB_FLEX_2_ID_, thumb_flex_2_pos_step_);
        scscl_driver_-> set_position_step(THUMB_FLEX_3_ID_, thumb_flex_3_pos_step_);

        scscl_driver_-> set_position_step(FINGER1_MCP_LEFT_ID_, finger1_mcp_left_pos_step_);
        scscl_driver_-> set_position_step(FINGER1_MCP_RIGHT_ID_, finger1_mcp_right_pos_step_);
        scscl_driver_-> set_position_step(FINGER1_FLEX_2_ID_, finger1_flex_2_pos_step_);

        scscl_driver_-> set_position_step(FINGER2_MCP_LEFT_ID_, finger2_mcp_left_pos_step_);
        scscl_driver_-> set_position_step(FINGER2_MCP_RIGHT_ID_, finger2_mcp_right_pos_step_);
        scscl_driver_-> set_position_step(FINGER2_FLEX_2_ID_, finger2_flex_2_pos_step_);

        scscl_driver_-> set_position_step(FINGER3_MCP_LEFT_ID_, finger3_mcp_left_pos_step_);
        scscl_driver_-> set_position_step(FINGER3_MCP_RIGHT_ID_, finger3_mcp_right_pos_step_);
        scscl_driver_-> set_position_step(FINGER3_FLEX_2_ID_, finger3_flex_2_pos_step_);

        scscl_driver_-> set_position_step(FINGER4_MCP_LEFT_ID_, finger4_mcp_left_pos_step_);
        scscl_driver_-> set_position_step(FINGER4_MCP_RIGHT_ID_, finger4_mcp_right_pos_step_);
        scscl_driver_-> set_position_step(FINGER4_FLEX_2_ID_, finger4_flex_2_pos_step_);
        
        sms_sts_driver_->set_position_step(SHOULDER_PITCH_ID_, shoulder_pitch_pos_step_);
        sms_sts_driver_->set_position_step(SHOULDER_ROLL_ID_, shoulder_roll_pos_step_);
        sms_sts_driver_->set_position_step(ELBOW_YAW_ID_, elbow_yaw_pos_step_);
        sms_sts_driver_->set_position_step(ELBOW_PITCH_ID_, elbow_pitch_pos_step_);
        sms_sts_driver_->set_position_step(WRIST_ROLL_ID_, wrist_roll_pos_step_);
        sms_sts_driver_->set_position_step(WRIST_YAW_ID_, wrist_yaw_pos_step_);
        sms_sts_driver_->set_position_step(WRIST_PITCH_ID_, wrist_pitch_pos_step_);
        /* */

        return hardware_interface::return_type::OK;
    }

    hardware_interface::CallbackReturn HOPEJrArmHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & previous_state)
    {
            //avoid unused variable warning
        (void)previous_state;

        return hardware_interface::CallbackReturn::SUCCESS;
    }

} // namespace hopejr_arm_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(hopejr_arm_hardware::HOPEJrArmHardwareInterface, hardware_interface::SystemInterface)

double round_to_point2(double x) {
    return std::round(x / 0.2) * 0.2;
}

double clamp(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}