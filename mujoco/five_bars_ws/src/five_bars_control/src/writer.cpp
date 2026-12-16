// writer : fait suivre au stylo une liste de points (pour écrire "INSA").
//
//   /pen_target (geometry_msgs/Point, m)  et  /pen_down (std_msgs/Bool)
//
// Paramètres : points = [x, y, stylo, x, y, stylo, ...] en mm (stylo : 1 = écrit, 0 = levé),
//              speed (mm/s), rate_hz, start_delay (s).

#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

class Writer : public rclcpp::Node
{
public:
  Writer()
  : Node("writer")
  {
    points_ = declare_parameter<std::vector<double>>("points", std::vector<double>{});
    speed_ = declare_parameter("speed", 10.0);       // mm/s
    rate_hz_ = declare_parameter("rate_hz", 50.0);

    // Départ : position "home" du stylo (en mm)
    x_ = 73.45;
    y_ = 202.2;
    i_ = 0;

    // On attend que la simulation tourne (premier /joint_states) avant d'écrire,
    // sinon les commandes sont perdues pendant le démarrage des contrôleurs.
    start_delay_ = declare_parameter("start_delay", 3.0);   // s, après le premier /joint_states
    ready_ = false;
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](const sensor_msgs::msg::JointState &) {
        if (!ready_) {
          ready_ = true;
          ready_time_ = now();
          RCLCPP_INFO(get_logger(), "simulation prete, debut dans %.1f s", start_delay_);
        }
      });

    pub_ = create_publisher<geometry_msgs::msg::Point>("/pen_target", 10);
    pen_pub_ = create_publisher<std_msgs::msg::Bool>("/pen_down", 10);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz_), [this]() {step();});

    RCLCPP_INFO(get_logger(), "writer : %zu points a suivre", points_.size() / 3);
  }

private:
  void step()
  {
    // Pas encore prêt : on n'envoie rien
    if (!ready_ || (now() - ready_time_).seconds() < start_delay_) {
      return;
    }

    // Tous les points ont été atteints : on s'arrête
    if (i_ >= points_.size() / 3) {
      return;
    }

    // Point visé et état du stylo pour y aller
    const double tx = points_[3 * i_];
    const double ty = points_[3 * i_ + 1];
    const bool down = points_[3 * i_ + 2] > 0.5;

    // On avance d'un petit pas vers le point visé
    const double pas = speed_ / rate_hz_;   // mm par tick
    const double dx = tx - x_;
    const double dy = ty - y_;
    const double d = std::hypot(dx, dy);
    if (d <= pas) {
      x_ = tx;          // point atteint : on passe au suivant
      y_ = ty;
      i_++;
    } else {
      x_ += pas * dx / d;
      y_ += pas * dy / d;
    }

    // On publie la position en METRES et l'état du stylo
    geometry_msgs::msg::Point p;
    p.x = x_ / 1000.0;
    p.y = y_ / 1000.0;
    pub_->publish(p);

    std_msgs::msg::Bool b;
    b.data = down;
    pen_pub_->publish(b);
  }

  std::vector<double> points_;
  double speed_, rate_hz_;
  double x_, y_;
  std::size_t i_;
  double start_delay_;
  bool ready_;
  rclcpp::Time ready_time_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pen_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Writer>());
  rclcpp::shutdown();
  return 0;
}
