// drawer : publie une suite de positions de stylo qui forment un cercle.
//
//   /pen_target (geometry_msgs/Point, m), à la fréquence `rate_hz`
//
// Paramètres : center_x, center_y, radius (m), period (s, durée d'un tour), rate_hz.
// Valeurs par défaut = config/drawer.yaml : le cercle est centré sous la position "home"
// du stylo (0.07345, 0.20220). La home est presque en bout de bras : un cercle centré
// dessus sortirait de l'espace de travail.

#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"

class Drawer : public rclcpp::Node
{
public:
  Drawer()
  : Node("drawer")
  {
    center_x_ = declare_parameter("center_x", 0.07345);
    center_y_ = declare_parameter("center_y", 0.18000);
    radius_ = declare_parameter("radius", 0.015);
    period_ = declare_parameter("period", 6.0);
    const double rate_hz = declare_parameter("rate_hz", 50.0);

    pub_ = create_publisher<geometry_msgs::msg::Point>("/pen_target", 10);
    start_ = now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz), [this]() {step();});

    RCLCPP_INFO(
      get_logger(), "drawer : cercle centre (%.4f, %.4f) m, rayon %.4f m, %.1f s par tour",
      center_x_, center_y_, radius_, period_);
  }

private:
  void step()
  {
    const double t = (now() - start_).seconds();
    const double angle = 2.0 * M_PI * t / period_;
    geometry_msgs::msg::Point p;
    p.x = center_x_ + radius_ * std::cos(angle);
    p.y = center_y_ + radius_ * std::sin(angle);
    pub_->publish(p);
  }

  double center_x_, center_y_, radius_, period_;
  rclcpp::Time start_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Drawer>());
  rclcpp::shutdown();
  return 0;
}
