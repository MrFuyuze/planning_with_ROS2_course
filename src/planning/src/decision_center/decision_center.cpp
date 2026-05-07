#include "decision_center.h"

namespace Planning
{
    DecisionCenter::DecisionCenter()
    {
        RCLCPP_INFO(rclcpp::get_logger("decision_center"), "decision_center create");

        // 读取配置文件
        decision_config_ = std::make_unique<ConfigReader>();
        decision_config_->read_decision_config();
    }

    // 路径决策
    void DecisionCenter::make_path_decision(const std::shared_ptr<VehicleBase> &car, const std::vector<std::shared_ptr<VehicleBase>> &obses)
    {
        if (obses.empty())
        {
            return;
        }
        // 初始化
        sl_points_.clear();
        const double left_bound_l = decision_config_->pnc_map().road_half_width_ * 1.5;              // 道路左边界
        const double right_bound_l = -decision_config_->pnc_map().road_half_width_ / 2.0;             // 道路右边界
        const double dis_time = static_cast<double>(decision_config_->local_path().path_size_ - 50); // 开始考虑障碍物的范围
        const double least_length = std::max(car->ds_dt() * dis_time, 30.0);                         // 最小便道距离
        const double referline_end_length = decision_config_->refer_line().front_size_ * decision_config_->pnc_map().segment_len_;
        SLPoint p;

        // 针对每个障碍物计算点位
        for (const auto &obs : obses)
        {
            const double obs_dis_s = obs->s() - car->s();
            if (obs_dis_s > referline_end_length || obs_dis_s < -least_length)
            {
                continue;
            }

            if (obs->l() > right_bound_l && obs->l() < left_bound_l && fabs(obs->dl_dt()) < min_speed && obs->ds_dt() < car->ds_dt() / 2.0)
            {
                p.s_ = obs->s() + obs->ds_dt() * obs_dis_s / (car->ds_dt() - obs->ds_dt()); // 虚拟障碍物位置
                const double obs_left_bound_l = obs->l() + obs->width() / 2.0;              // 障碍物左边界
                const double obs_right_bound_l = obs->l() - obs->width() / 2.0;             // 障碍物右边界
                const double left_width = left_bound_l - obs_left_bound_l;                  // 左边宽度
                const double right_width = obs_right_bound_l - right_bound_l;               // 右边宽度

                if (left_width > car->width() + decision_config_->decision().safe_dis_l_ * 2.0) // 如果 左边宽度够通过
                {
                    p.l_ = (left_bound_l + obs_left_bound_l) / 2.0;
                    p.type_ = static_cast<int>(SLPointType::LEFT_PASS);
                    sl_points_.emplace_back(p);
                }
                else
                {
                    if (right_width > car->width() + decision_config_->decision().safe_dis_l_ * 2.0) // 如果 右边宽度能通过
                    {
                        p.l_ = (right_bound_l + obs_right_bound_l) / 2.0;
                        p.type_ = static_cast<int>(SLPointType::RIGHT_PASS);
                        sl_points_.emplace_back(p);
                    }
                    else // 两边都不可以通过
                    {
                        p.l_ = 0.0;
                        p.s_ = obs->s() - decision_config_->decision().safe_dis_s_;
                        p.type_ = static_cast<int>(SLPointType::STOP);
                        sl_points_.emplace_back(p);
                        RCLCPP_INFO(rclcpp::get_logger("decision_center"), "----stop obs, p:(s = %.2f, l = %.2f)", p.s_, p.l_);
                        break; // 后续的障碍物不需要考虑
                    }
                }
            }
        }
        if (sl_points_.empty())
        {
            return;
        }

        // 头尾处理
        SLPoint p_start; // 最开始的点
        p_start.s_ = sl_points_[0].s_ - least_length;
        p_start.l_ = 0.0;
        p_start.type_ = static_cast<int>(SLPointType::START); // 尾插
        sl_points_.emplace(sl_points_.begin(), p_start);      // 头插

        if (sl_points_.back().type_ != static_cast<int>(SLPointType::STOP))
        {
            SLPoint p_end;
            p_end.s_ = sl_points_.back().s_ + least_length;
            p_end.l_ = 0.0;
            p_end.type_ = static_cast<int>(SLPointType::END); // 尾插
            sl_points_.emplace_back(p_end);                   // 头插
        }
    }

    // 速度决策
    void DecisionCenter::make_speed_decision(const std::shared_ptr<VehicleBase> &car, const std::vector<std::shared_ptr<VehicleBase>> &obses)
    {
        if (obses.empty()) // 没有障碍物
        {
            return;
        }

        sl_points_.clear();
        const double ori_dis_time = static_cast<double>(decision_config_->local_speeds().speed_size_ - 50); // 开始考虑障碍物的距离 50
        const double ori_dis = ori_dis_time * decision_config_->main_car().speed_ori_;                      // 开始考虑障碍物的速度  50
        const double real_break_time = (ori_dis_time+ static_cast<double>(decision_config_->local_speeds().speed_size_)) / 2.0;   // 真实的制动时间

        STPoint p;

        // 针对每个障碍物计算便道点位
        for (const auto &obs : obses)
        {
            const double obs_dis_s = obs->s_2path() + car->speed();
            const double follow_safe_dis = obs->ds_dt_2path() * 50.0;  // 跟车的安全距离
            if (obs_dis_s > ori_dis || obs_dis_s < -decision_config_->decision().safe_dis_s_)
            {
                continue;
            }
            double t_in;        // 切入时间
            double t_out;       // 切出时间

            if(fabs(obs->l2path()) < obs->width() / 2.0 )// 障碍物已经占据了路径
            {
                if (fabs(obs->dl_dt_2path()) < min_speed)   // 并且侧向速度很低
                {
                    if (obs->ds_dt_2path() > car->speed() + 0.5)    // 如果障碍物纵向车速大于主车
                    {
                        continue;
                    }
                    // 计算初始的st 切入和切除时间
                    obs->update_t0();           // 计时
                    p.t0_ = obs->t0();
                    p.s0_ = obs_dis_s + obs->ds_dt_2path() * p.t0_ - ori_dis;
                    t_in = 0.0;                 // 从一开始切入
                    t_out = decision_config_->local_speeds().speed_size_;       //  切出时间为计时最后
                    RCLCPP_INFO(rclcpp::get_logger("decision_center"), "----obs_dis_s = %.2f, p.t0_ = %.2f , p.s0_ = %.2f, t_in = %.2f, t_out = %.2f", 
                    obs_dis_s, p.t0_, p.s0_, t_in, t_out);
                    // 计算 st点位
                    p.t_ = p.t0_ + real_break_time;
                    p.s_2path_ = obs_dis_s - follow_safe_dis + obs->ds_dt_2path() * p.t_;
                    p.ds_dt_2path_ = obs->ds_dt_2path();
                    p.type_ = static_cast<int>(STPointType::STOP);
                    st_points_.emplace_back(p);
                    RCLCPP_INFO(rclcpp::get_logger("decision_center"),"---- stop or follow p.s_2path_ = %.2f, p.t_ = %.2f, p.ds_dt_2path_ = %.2f ", 
                    p.s_2path_, p.t_, p.ds_dt_2path_ );
                    obs->update_t_in_out(p.t_, t_in, t_out);
                    break;
                }
            }
            else   // 障碍物没有占据路径
            {
                if (fabs(obs->dl_dt_2path()) < min_speed)   // 障碍物初度底 无需让行 
                {
                    continue;
                }
                
                if (decision_config_->main_car().speed_ori_ < min_speed)    // 主车速度底 无需抢行 让行 
                {
                    continue;
                }
                const double car_dis_time = obs_dis_s / decision_config_->main_car().speed_ori_;    // 主车到达障碍物S位置时间
                const double obs_dis_time = (0.0 -  obs->l2path()) / obs->dl_dt_2path();            // 障碍物中心到达路径时间
                if (obs_dis_time < 0.0)  // 障碍物是远离路径方向
                {
                    continue;
                }

                // 确定初始s和t
                obs->update_t0(); // 计时
                p.t0_ = obs->t0();
                p.s0_ = obs_dis_s - ori_dis ;
                
                // 计算切入和切出时间
                const double delta_t = decision_config_->decision().safe_dis_s_ / decision_config_->main_car().speed_ori_;  // 计算安全时间
                const double half_through_time = fabs((obs->length()) / 2.0) / obs->dl_dt_2path();    // 半个车身穿过路径的时间
                t_in = obs_dis_time - half_through_time ;
                t_out = obs_dis_time + half_through_time ; 
                RCLCPP_INFO(rclcpp::get_logger("decision_center"), "-----obs_dis_s= %.2f, p.t0_= %.2f, p.s0_= %.2f, car_dis_time= %.2f, obs_dis_time= %.2f, t_in= %.2f, t_out= %.2f, delta_t= %.2f", 
                        obs_dis_s, p.t0_, p.s0_, car_dis_time, obs_dis_time, t_in, t_out, delta_t);

                //  计算 st 点
                if (car_dis_time > obs_dis_time && car_dis_time < t_out + delta_t)  // 让行
                {
                    p.t_ = t_out;
                    p.s_2path_ = obs_dis_s - decision_config_->decision().safe_dis_s_;
                    p.ds_dt_2path_ = decision_config_->main_car().speed_ori_;
                    p.type_ = static_cast<int>(STPointType::GIVE_WAY);
                    st_points_.emplace_back(p);
                    RCLCPP_INFO(rclcpp::get_logger("decision_center"), "-----give way: p.s_2path_= %.2f, p.t_= %.2f, p.ds_dt_2path_= %.2f, ",
                        p.s_2path_, p.t_, p.ds_dt_2path_);

                }
                else if (car_dis_time < obs_dis_time && car_dis_time > t_in - delta_t)  // 抢行
                {
                    p.t_ = t_in;
                    p.s_2path_ = obs_dis_s + decision_config_->decision().safe_dis_s_;
                    p.ds_dt_2path_ = decision_config_->main_car().speed_ori_;
                    p.type_ = static_cast<int>(STPointType::PUSH_OUT);
                    st_points_.emplace_back(p);
                    RCLCPP_INFO(rclcpp::get_logger("decision_center"), "-----give way: p.s_2path_= %.2f, p.t_= %.2f, p.ds_dt_2path_= %.2f, ",
                        p.s_2path_, p.t_, p.ds_dt_2path_);
                }
                obs->update_t_in_out(p.t_,t_in, t_out);
            }
        }
        if (st_points_.empty())
        {
            return;
        }

        // 整个过程的起点
        STPoint p_start;
        p_start.t_ = st_points_[0].t0_;
        p_start.s_2path_ = st_points_[0].s0_;
        p_start.ds_dt_2path_ = decision_config_->main_car().speed_ori_;
        p_start.type_ = static_cast<int>(STPointType::START); 
        st_points_.emplace(st_points_.begin(), p_start);

        // 整个过程的终点
        STPoint p_end;
        p_end.t_ = decision_config_->local_speeds().speed_size_;
        p_end.s_2path_ = st_points_.back().s_2path_ + st_points_.back().ds_dt_2path_ * (p_end.t_ - st_points_.back().t_);
        p_end.ds_dt_2path_ = st_points_.back().ds_dt_2path_;
        p_end.type_ = static_cast<int>(STPointType::END); 
        st_points_.emplace_back(p_end);

        RCLCPP_INFO(rclcpp::get_logger("decision_center"), "-----p_start:( s = %.2f, t_= %.2f, ds_dt_2path_= %.2f), p_end:( s = %.2f, t_= %.2f, ds_dt_2path_= %.2f),  ",
                        p_start.s_2path_, p_start.t_, p_start.ds_dt_2path_, p_end.s_2path_, p_end.t_, p_end.ds_dt_2path_);
    }
}