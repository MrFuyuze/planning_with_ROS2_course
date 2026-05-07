

#include "local_speeds_smoother.h"

namespace Planning
{
    LocalSpeedsSmoother::LocalSpeedsSmoother() // 速度平滑器
    {
        RCLCPP_INFO(rclcpp::get_logger("local_speed"), "local_speeds_smoother created");

        // 读取配置
        local_speeds_config_ = std::make_unique<ConfigReader>();
        local_speeds_config_->read_local_path_config();
    }

    void LocalSpeedsSmoother::smooth_local_speeds(LocalSpeeds speeds)   // 平滑速度
    {
        RCLCPP_INFO(rclcpp::get_logger(""), "local speeds smoothed");
        // void(speeds);
        (void)speeds; 
    }

} // namespace Planning