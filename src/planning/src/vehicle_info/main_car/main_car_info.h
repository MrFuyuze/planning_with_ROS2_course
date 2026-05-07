#ifndef MAIN_CAR_BASE_H_
#define MAIN_CAR_BASE_H_

#include "vehicle_info_base.h"

namespace Planning
{
    class MainCar : public VehicleBase // 主车
    {
    public:
        MainCar();

        void vehicle_cartesian_to_frenet(const Referline &refer_line) override;
        void vehicle_cartesian_to_frenet_2path(const LocalPath &local_path, const Referline &refer_line, const std::shared_ptr<VehicleBase> &car) override; //在路径上的投影

    };
} // namespace Planning
#endif // MAIN_CAR_BASE_H_