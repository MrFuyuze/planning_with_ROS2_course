#ifndef CURVE_H_
#define CURVE_H_

#include "rclcpp/rclcpp.hpp"
#include "base_msgs/msg/referline.hpp"
#include "base_msgs/msg/local_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <cmath>

namespace Planning
{
    using base_msgs::msg::LocalPath;
    using base_msgs::msg::Referline;
    using geometry_msgs::msg::PoseStamped;
    using nav_msgs::msg::Path;

    constexpr double delta_s_min = 1.0;
    constexpr double kMathEpsilon = 1.0e-6;

    class Curve //  曲线
    {
    public:
        Curve() = default;

        static double NormalizeAngle(const double &angle); // 将将度约束[-pi ,pi]

        // 笛卡尔转frent
        static void cartesian_to_frent( const double &x, const double &y, const double &theta, const double &speed, const double &a, const double &kappa,
                                        const double &rs, const double &rx, const double &ry, const double &rtheta, const double &rkappa, const double &rdkappa, 
                                        double &s, double &ds_dt,  double &dds_dt,  double &l,  double &dl_ds,  double &dl_dt, double &ddl_ds, double &ddl_dt
                                    );

        // frent转笛卡尔
        static void frent_to_cartesian(const double &s, const double &ds_dt,  const double &dds_dt, const double &l,  const double &dl_ds,  const double &ddl_ds, 
                                        const double &rs, const double &rx, const double &ry, const double &rtheta, const double &rkappa, const double &rdkappa, 
                                        double &x, double &y, double &theta, double &speed, double &a, double &kappa
                                    );

        // 找到匹配点下标
        static int find_math_point(const Path &path, const int &last_match_point_index, const PoseStamped &target_point); // 利用上一帧
        static int find_math_point(const Referline &path, const PoseStamped &target_point);     // 在参考线上查找匹配点下标
        static int find_math_point(const LocalPath &path, const PoseStamped &target_point);     // 在路径上查找匹配点下标
        static int find_math_point(const Referline &path, const double &rs);                    // 通过 rs 查找匹配点下标

        // 找到投影点
        static void find_projection_point(const Referline &referline, const PoseStamped &target_point,
                                        double &rs, double &rx, double &ry,
                                        double &rtheta, double &rkappa, double &rdkappa);
        
        static void find_projection_point(const LocalPath &path, const PoseStamped &target_point,
                                        double &rs, double &rx, double &ry,
                                        double &rtheta, double &rkappa, double &rdkappa);

        // 计算投影点参数
        static void cal_projection_param(Referline &refer_line);    // 参考线
        static void cal_projection_param(LocalPath &local_path);    // 路径
    };

} // Planning
#endif // CURVE_H_
