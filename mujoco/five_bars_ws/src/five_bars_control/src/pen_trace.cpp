// pen_trace : dessine dans RViz le chemin suivi par la pointe du stylo.
//
//   TF base -> pen_tip  -->  /five_bars/pen_trace (visualization_msgs/Marker, ligne)
//   /pen_down (std_msgs/Bool) : on ne trace que quand le stylo est baissé.
//
// Le trait en cours a l'id 0. Quand le stylo se relève puis se rebaisse, le trait fini est
// gardé sous un autre id (1, 2, ...) et un nouveau trait commence : pas de ligne entre les
// lettres. Sans message sur /pen_down, le stylo est considéré comme baissé.

#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

using namespace std::chrono_literals;

class PenTrace : public rclcpp::Node
{
public:
  PenTrace()
  : Node("pen_trace")
  {
    // Nombre maximum de points gardés (les plus anciens sont effacés)
    max_points_ = declare_parameter("max_points", 2000);

    // Outils pour lire les TF (positions des pièces du robot)
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Topic sur lequel on publie le tracé pour RViz
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("/five_bars/pen_trace", 10);

    // Stylo baissé ou levé (publié par writer)
    pen_down_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/pen_down", 10, [this](const std_msgs::msg::Bool & msg) {pen_down_ = msg.data;});

    // Appelle step() toutes les 50 ms (20 fois par seconde)
    timer_ = create_wall_timer(50ms, [this]() {step();});

    RCLCPP_INFO(get_logger(), "pen_trace prêt : publie /five_bars/pen_trace");
  }

private:
  void step()
  {
    // 1. Où est la pointe du stylo par rapport au socle ("base") ?
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform("base", "pen_tip", tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Pas encore de TF : %s", ex.what());
      return;  // la simulation n'est pas encore lancée
    }

    geometry_msgs::msg::Point p;
    p.x = t.transform.translation.x;
    p.y = t.transform.translation.y;
    p.z = t.transform.translation.z + 0.02;  // 2 cm au-dessus, pour ne pas être caché par le robot

    // 2. Stylo levé : on ne trace pas, et le prochain point commencera un nouveau trait
    if (!pen_down_) {
      new_stroke_ = !points_.empty();
      return;
    }
    if (new_stroke_) {
      publish(points_, next_stroke_id_++);  // le trait fini reste affiché
      points_.clear();
      new_stroke_ = false;
    }

    // 3. Si le stylo n'a presque pas bougé (< 0,5 mm), on n'ajoute pas de point
    if (!points_.empty()) {
      const auto & last = points_.back();
      if (std::hypot(p.x - last.x, p.y - last.y) < 0.0005) {
        return;
      }
    }
    points_.push_back(p);
    if (static_cast<int>(points_.size()) > max_points_) {
      points_.erase(points_.begin());
    }

    // 4. On publie le trait en cours
    publish(points_, 0);
  }

  // Publie une ligne qui relie les points
  void publish(const std::vector<geometry_msgs::msg::Point> & points, int id)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "base";            // les points sont exprimés dans le repère du socle
    m.header.stamp = now();
    m.ns = "pen_trace";
    m.id = id;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;  // une ligne qui relie les points
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.004;                     // épaisseur du trait : 2 mm
    m.color.r = 1.0;                       // couleur : magenta
    m.color.g = 0.0;
    m.color.b = 1.0;
    m.color.a = 1.0;                       // opaque
    m.points = points;
    marker_pub_->publish(m);
  }

  int max_points_;
  std::vector<geometry_msgs::msg::Point> points_;
  bool pen_down_ = true;
  bool new_stroke_ = false;
  int next_stroke_id_ = 1;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pen_down_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PenTrace>());
  rclcpp::shutdown();
  return 0;
}
