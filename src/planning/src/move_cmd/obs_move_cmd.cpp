
#include "obs_move_cmd.h"

namespace Planning
{
    ObsMoveCmd::ObsMoveCmd() : Node("obs_move_cmd_node") // 主车运动指令
    {
        RCLCPP_INFO(this->get_logger(), "obs_move_cmd_node created");

         // 读取配置文件，获取父子坐标
        obs_move_cmd_config_ = std::make_unique<ConfigReader>();
        obs_move_cmd_config_->read_move_cmd_config();

        // 初始化
        for (int i = 0; i < obs_move_cmd_config_->scenario().obs_num_; i++)
        {
            ObsParm obs_parm;
            obs_parm.obs_ = std::make_shared<ObsCar>(i+1);
            obs_parm.obs_broadcaster_ = std::make_shared<TransformBroadcaster>(this);

            obs_parm.pos_x_ = obs_parm.obs_->loc_point().pose.position.x;
            obs_parm.pos_y_ = obs_parm.obs_->loc_point().pose.position.y;
            obs_parm.theta_ = obs_parm.obs_->theta();
            obs_parm.speed_ = obs_parm.obs_->speed();

            obses_parm.emplace_back(obs_parm);
        }

        // 让车俩运动起来
        timer_ = this->create_wall_timer(0.1s, std::bind(&ObsMoveCmd::obs_broadcast_tf, this));
        
    }
     void ObsMoveCmd::obs_broadcast_tf()     //广播坐标变化
        {
            for (auto &obs_parm : obses_parm)
            {
                // 创建消息对象
                TransformStamped transform_data;
                transform_data.header.stamp = this->now();
                transform_data.header.frame_id = obs_move_cmd_config_->pnc_map().frame_;
                transform_data.child_frame_id = obs_parm.obs_->child_frame();

                // 赋值
                transform_data.transform.translation.x = obs_parm.pos_x_;
                transform_data.transform.translation.y = obs_parm.pos_y_;
                const double speed_x = obs_parm.speed_ * std::cos(obs_parm.theta_);
                const double speed_y = obs_parm.speed_ * std::sin(obs_parm.theta_);
                obs_parm.pos_x_ += speed_x;
                obs_parm.pos_y_ += speed_y;

                tf2::Quaternion qtn;
                qtn.setRPY(0.0, 0.0, obs_parm.theta_);
                transform_data.transform.rotation.x = qtn.getX();
                transform_data.transform.rotation.y = qtn.getY();
                transform_data.transform.rotation.z = qtn.getZ();
                transform_data.transform.rotation.w = qtn.getW();

                // 广播消息
                RCLCPP_INFO(this->get_logger(), "obs_move_cmd, id=%f, pos:(%.2f, %.2f), speed_xy:(%.2f, %.2f), theta:%.2f",
                                                obs_parm.obs_->id(), obs_parm.pos_x_, obs_parm.pos_y_, speed_x, speed_y, obs_parm.theta_);
                obs_parm.obs_broadcaster_->sendTransform(transform_data);

            }
            
        }

} // namespace Planning

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Planning::ObsMoveCmd>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}