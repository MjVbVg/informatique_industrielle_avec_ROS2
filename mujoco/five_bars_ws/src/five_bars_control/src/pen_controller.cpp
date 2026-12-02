// pen_controller : reçoit une position de stylo (x, y) et commande les moteurs.
//
//   /pen_target (geometry_msgs/Point, m)
//        --> modèle géométrique inverse (five_bars_kinematics)
//        --> vérification des débattements q1, q4
//        --> /forward_position_controller/commands (std_msgs/Float64MultiArray [q1, q4], rad)
//
// La géométrie et les débattements sont des paramètres ROS, remplis par
// draw.launch.py depuis five_bars_description/config/geometry.yaml.

#include <chrono>
#include <memory>

#include "five_bars_kinematics/kinematics.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace fbk = five_bars_kinematics;

class PenController : public rclcpp::Node
{
public:
  PenController()
  : Node("pen_controller")
  {
    // Géométrie (m) — valeurs par défaut = geometry.yaml du projet
    geometry_.l0 = declare_parameter("geometry.l0", 0.13798);
    geometry_.l1 = declare_parameter("geometry.l1", 0.080);
    geometry_.l2 = declare_parameter("geometry.l2", 0.157);
    geometry_.l3 = declare_parameter("geometry.l3", 0.147);
    geometry_.l4 = declare_parameter("geometry.l4", 0.079);
    geometry_.pen_dx = declare_parameter("geometry.pen_dx", -0.016);
    geometry_.pen_dy = declare_parameter("geometry.pen_dy", 0.021);

    // Débattements des moteurs (rad)
    q1_min_ = declare_parameter("limits.q1_min", 0.5236);
    q1_max_ = declare_parameter("limits.q1_max", 2.9671);
    q4_min_ = declare_parameter("limits.q4_min", 0.1745);
    q4_max_ = declare_parameter("limits.q4_max", 2.6180);

    const auto command_topic = declare_parameter<std::string>(
      "command_topic", "/forward_position_controller/commands");

    command_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(command_topic, 10);
    target_sub_ = create_subscription<geometry_msgs::msg::Point>(
      "/pen_target", 10,
      [this](const geometry_msgs::msg::Point & msg) {onTarget(msg);});

    RCLCPP_INFO(get_logger(), "pen_controller prêt : /pen_target -> %s", command_topic.c_str());
  }

private:
  void onTarget(const geometry_msgs::msg::Point & msg)
  {
    const fbk::PenPosition target{msg.x, msg.y};

    const auto q = fbk::inverseKinematics(target, geometry_);
    if (!q) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Point (%.4f, %.4f) m inatteignable (ou modèle inverse pas encore implémenté) : "
        "aucune commande envoyée.", target.x, target.y);
      return;
    }

    if (q->q1 < q1_min_ || q->q1 > q1_max_ || q->q4 < q4_min_ || q->q4 > q4_max_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Point (%.4f, %.4f) m : angles (q1=%.3f, q4=%.3f) rad hors débattements, "
        "aucune commande envoyée.", target.x, target.y, q->q1, q->q4);
      return;
    }

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data = {q->q1, q->q4};
    command_pub_->publish(cmd);
  }

  fbk::Geometry geometry_{};
  double q1_min_, q1_max_, q4_min_, q4_max_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr target_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PenController>());
  rclcpp::shutdown();
  return 0;
}
