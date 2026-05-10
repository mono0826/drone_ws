#include <vector>
#include <Eigen/Dense>
#include <math.h>
#include <tuple>

struct Pose
{
    Eigen::Vector3d pos;
    Eigen::Vector3d vel;
    Eigen::Vector3d acc;
    double yaw;
};

class CircleCoveragePose
{
    private:
        double center_x; // 圆心x坐标
        double center_y; // 圆心y坐标
        double center_z; // 圆心z坐标
        double radius; // 半径
        double yaw_step; // 角度步长

    public:
        CircleCoveragePose(double center_x, double center_y, double center_z, double radius, double yaw_step): center_x(center_x), center_y(center_y), center_z(center_z), radius(radius), yaw_step(yaw_step) {}

    std::vector<Pose> generate_coverage_path()
    {
        std::vector<Pose> coverage_path;
        Eigen::Vector3d pos;
        double theta = 0;
        for(theta = 0; theta < 2 * M_PI; theta += yaw_step)
        {
            pos[0] = center_x + radius * cos(theta);
            pos[1] = center_y + radius * sin(theta);
            pos[2] = center_z;
            coverage_path.push_back(Pose{pos, Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 0), theta});
        }
        return coverage_path;
    }

};