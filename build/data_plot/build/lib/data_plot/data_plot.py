import rclpy
from rclpy.node import Node
from base_msgs.msg import PlotInfo
import numpy as np
import matplotlib.pyplot as plt


class PlotData(Node):
    def __init__(self):
        super().__init__("data_plot_node")
        self.get_logger().info(" data_plot_node created" )
        
        # 订阅绘图信息
        self.subscription = self.create_subscription(PlotInfo, "planning/plot_info", self.do_plot, 10)

    def do_plot(self, plot_info):
        plt.clf()               # 清空绘图区域
        if not plot_info.trajectory_info.local_trajectory:   # 确保数组不为空
            self.get_logger().warn("Received empty trajectory info")
            return
        
        # 从已有的数组创建数组
        s = np.asarray(
            [
                point.path_point.s
                for point in plot_info.trajectory_info.local_trajectory
            ]
            )
        
        l = np.asarray(
            [
                point.path_point.l
                for point in plot_info.trajectory_info.local_trajectory
            ]
            )
        dl_ds = np.asarray(
            [
                point.path_point.dl_ds
                for point in plot_info.trajectory_info.local_trajectory
            ]
            )
        theta = np.asarray(
            [
                point.path_point.theta
                for point in plot_info.trajectory_info.local_trajectory
            ]
            )
        kappa = np.asarray(
            [
                point.path_point.kappa
                for point in plot_info.trajectory_info.local_trajectory
            ]
            )
        t = np.asarray(
            [
                point.speed_point.t
                for point in plot_info.trajectory_info.local_trajectory
            ]
            )
        s_2path = np.asarray(
            [
                point.speed_point.s_2path
                for point in plot_info.trajectory_info.local_trajectory
            ]
            )
        speed = np.asarray(
            [
                point.speed_point.speed
                for point in plot_info.trajectory_info.local_trajectory
            ]
            )
        acceleration = np.asarray(
            [
                point.speed_point.acceleration
                for point in plot_info.trajectory_info.local_trajectory
            ]
            )
        # 创建字图  4行1列
        fig1 = plt.subplot(4, 1, 1)
        fig2 = plt.subplot(4, 1, 2)
        fig3 = plt.subplot(4, 1, 3)
        fig4 = plt.subplot(4, 1, 4)
        
        # 选择fig 1
        plt.sca(fig1)
        plt.plot(s, l, color="green", label="l", linestyle="solid")    #绘制l关于s  图
        
        # 绘制障碍物
        for obs in plot_info.obs_info:
            s_left = obs.s - obs.obs_length / 2.0           # 绘制上下左右边界
            s_right = obs.s + obs.obs_length / 2.0
            l_bottom = obs.l - obs.obs_width / 2.0
            l_up = obs.l + obs.obs_width / 2.0
            
            # 绘制障碍物多边形
            p_sl = plt.Polygon(
                xy=[
                    [s_left, l_bottom],
                    [s_right, l_bottom],
                    [s_right, l_up],
                    [s_left, l_up]
                ],
                color="blue",
                alpha=0.8,
            )
            fig1.add_patch(p_sl)        # 添加这个多边形绘图区中
        plt.title("ls info")
        plt.xlabel("s")
        plt.legend()
            
            
        # 绘制 fig2
        plt.sca(fig2)
        plt.plot(s, dl_ds, color="red", label="dl_ds", linestyle="solid")           # 斜率关于s
        plt.plot(s, theta, color="orange", label="theta", linestyle="solid")        # 行相角
        plt.plot(s, kappa, color="cyan", label="kappa", linestyle="solid")          # 曲率
        plt.title("ls params")
        plt.xlabel("s")
        plt.legend()
        
        # 绘制 fig3
        plt.sca(fig3)
        plt.plot(t, s_2path, color="green", label="s_2path", linestyle="solid")      
        for obs in plot_info.obs_info:
            delta_s = obs.ds_dt_2path * (obs.t_out - obs.t_in)
            s_left_bottom = obs.s_2path - obs.obs_length / 2.0
            s_left_up = obs.s_2path + obs.obs_length / 2.0
            s_right_bottom = s_left_bottom + delta_s
            s_right_up = s_left_up + delta_s
            
            # 绘制障碍物多边形
            p_st = plt.Polygon(
                xy=[
                    [obs.t_in, s_left_bottom],
                    [obs.t_out, s_right_bottom],
                    [obs.t_out, s_right_up],
                    [obs.t_in, s_left_up],
                ],
                color="blue",
                alpha=0.8,
            )
            fig3.add_patch(p_st)  # 添加多边形到绘图区
        plt.title("st info")
        plt.xlabel("t")
        plt.legend()
        
        
        # 绘制 fig4
        plt.sca(fig4)
        plt.plot(t, speed, color="red", label="speed", linestyle="solid")
        plt.plot(t, acceleration, color="red", label="acceleration", linestyle="solid")
        plt.title("st params")
        plt.xlabel("t")
        plt.legend()
        
        # plt.draw()
        plt.pause(0.05)         #暂停一小段时间 不会阻塞



def main(args=None):
    rclpy.init(args=args)
    plot_node = PlotData()
    
    try:
        rclpy.spin(plot_node)
    except KeyboardInterrupt:
        print("Interrupted bu user")
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
