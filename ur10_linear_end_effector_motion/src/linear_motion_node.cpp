// linear_motion_node.cpp
#include <ros/ros.h>
#include <std_msgs/Float32MultiArray.h>
#include <Eigen/Dense>
#include <vector>
#include <cmath>

using namespace Eigen;

// Basit DH tablosu ve IK tahmini kullanacağız (gerçek UR10 için bu sadeleştirilmiş bir örnektir)

// Varsayılan: 6 DOF UR10, sabit boyutlarla
const int DOF = 6;
const double LINK_LENGTH = 0.4; // Örnek bağlantı uzunluğu (basitleştirilmiş)

ros::Publisher angle_pub;

// Noktaları doğrusal aralıklarla interpolasyon yapar
std::vector<Vector3d> interpolatePoints(Vector3d p0, Vector3d p1, double step = 0.1) {
    std::vector<Vector3d> path;
    Vector3d delta = p1 - p0;
    double dist = delta.norm();
    int steps = std::ceil(dist / step);

    for (int i = 0; i <= steps; ++i) {
        Vector3d point = p0 + (delta * (double(i) / steps));
        path.push_back(point);
    }
    return path;
}

// Basit ters kinematik fonksiyonu (gerçek bir robot için MoveIt veya KDL gerekir)
std::vector<double> inverseKinematics(Vector3d position) {
    std::vector<double> angles(DOF, 0.0);

    // Burada sadece örnek: tüm konumu ilk eklemde döndürme gibi basit bir açıya bölüyoruz
    double theta1 = atan2(position.y(), position.x());
    double r = sqrt(position.x()*position.x() + position.y()*position.y());
    double z = position.z();
    
    angles[0] = theta1;
    angles[1] = -0.2;
    angles[2] = 0.6;
    angles[3] = -0.6;
    angles[4] = -0.4;
    angles[5] = 0.5;

    return angles;
}

// Açı verisini yayınla
void publishAngles(const std::vector<double>& angles) {
    std_msgs::Float32MultiArray msg;
    msg.data = angles;
    angle_pub.publish(msg);
    ros::Duration(1.0).sleep(); // her hedef arasında 1 saniye bekle
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "linear_motion_node");
    ros::NodeHandle nh;
    angle_pub = nh.advertise<std_msgs::Float32MultiArray>("/ur10_arm/acilar", 10);

    if (argc != 7) {
        ROS_ERROR("Kullanim: rosrun ur10_kinematics linear_motion_node x0 y0 z0 x1 y1 z1");
        return 1;
    }

    Vector3d P0(atof(argv[1]), atof(argv[2]), atof(argv[3]));
    Vector3d P1(atof(argv[4]), atof(argv[5]), atof(argv[6]));

    std::vector<Vector3d> waypoints = interpolatePoints(P0, P1);
    ROS_INFO("%lu ara nokta olusturuldu.", waypoints.size());

    for (const auto& point : waypoints) {
        std::vector<double> angles = inverseKinematics(point);
        publishAngles(angles);
    }

    ROS_INFO("Hedefe ulasildi.");
    return 0;
}
