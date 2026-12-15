// pen_controller : reçoit une position de stylo (x, y) et commande les moteurs.
//
//   /pen_target (geometry_msgs/Point, m)
//        --> modèle géométrique inverse (five_bars_kinematics)
//        --> vérification des débattements q1, q4
//        --> vérification des collisions entre les bras
//        --> (option) limitation de la vitesse et de l'accélération des moteurs
//        --> /forward_position_controller/commands (std_msgs/Float64MultiArray [q1, q4], rad)
//
// La géométrie et les débattements sont des paramètres ROS, remplis par
// draw.launch.py / write.launch.py depuis five_bars_description/config/geometry.yaml.
//
// Limitation du mouvement : si limits.max_velocity et limits.max_acceleration sont > 0,
// pen_controller ne saute plus directement à la cible. Toutes les T = 1 / command_rate_hz
// secondes, il avance chaque moteur d'un pas, sans dépasser max_velocity * T par pas, et
// sans changer le pas de plus de max_acceleration * T² (le moteur part du repos et freine
// pour s'arrêter pile sur la cible). Avec les valeurs par défaut (0), la cible est envoyée
// telle quelle, dès sa réception.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "five_bars_kinematics/kinematics.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace fbk = five_bars_kinematics;

namespace
{

struct Vec2
{
  double x;
  double y;
};

Vec2 operator-(const Vec2 & a, const Vec2 & b) {return {a.x - b.x, a.y - b.y};}
double dot(const Vec2 & a, const Vec2 & b) {return a.x * b.x + a.y * b.y;}
double cross(const Vec2 & a, const Vec2 & b) {return a.x * b.y - a.y * b.x;}

// Distance du point p au segment [a, b]
double pointSegmentDistance(const Vec2 & p, const Vec2 & a, const Vec2 & b)
{
  const Vec2 ab = b - a;
  const double n2 = dot(ab, ab);
  const double t = n2 > 0.0 ? std::clamp(dot(p - a, ab) / n2, 0.0, 1.0) : 0.0;
  return std::hypot(p.x - a.x - t * ab.x, p.y - a.y - t * ab.y);
}

// Distance entre les segments [a, b] et [c, d] (0 s'ils se croisent)
double segmentDistance(const Vec2 & a, const Vec2 & b, const Vec2 & c, const Vec2 & d)
{
  const double d1 = cross(b - a, c - a);
  const double d2 = cross(b - a, d - a);
  const double d3 = cross(d - c, a - c);
  const double d4 = cross(d - c, b - c);
  if (d1 * d2 < 0.0 && d3 * d4 < 0.0) {
    return 0.0;
  }
  return std::min(
    {pointSegmentDistance(c, a, b), pointSegmentDistance(d, a, b),
      pointSegmentDistance(a, c, d), pointSegmentDistance(b, c, d)});
}

// Un moteur dont la vitesse et l'accélération sont limitées (unités : rad et pas de temps)
struct LimitedJoint
{
  double q = 0.0;     // dernière position commandée
  double step = 0.0;  // dernier pas (vitesse en rad par période)

  // Avance d'une période vers goal. max_step = vitesse max * T, max_change = accél. max * T²
  void advance(double goal, double max_step, double max_change)
  {
    const double d = goal - q;
    // Arrivée : on peut finir en un pas, puis s'arrêter au pas suivant
    if (std::abs(d) <= max_change && std::abs(d - step) <= max_change) {
      step = d;
      q = goal;
      return;
    }
    // Vitesse la plus grande qui permet encore de s'arrêter avant la cible :
    // v + (v - a) + (v - 2a) + ... <= |d|  =>  v = (-a + sqrt(a² + 8 a |d|)) / 2
    const double braking =
      0.5 * (-max_change + std::sqrt(max_change * max_change + 8.0 * max_change * std::abs(d)));
    const double wanted = std::copysign(std::min(max_step, braking), d);
    step = std::clamp(wanted, step - max_change, step + max_change);
    q += step;
  }

  bool atRest(double goal) const {return q == goal && step == 0.0;}
};

}  // namespace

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

    // Distance minimale (m) entre deux bras qui ne sont pas articulés ensemble
    min_arm_distance_ = declare_parameter("limits.min_arm_distance", 0.035);

    // Limitation du mouvement (0 = pas de limitation)
    max_velocity_ = declare_parameter("limits.max_velocity", 0.0);          // rad/s
    max_acceleration_ = declare_parameter("limits.max_acceleration", 0.0);  // rad/s²
    const double rate_hz = declare_parameter("command_rate_hz", 100.0);     // Hz
    period_ = 1.0 / rate_hz;

    const auto command_topic = declare_parameter<std::string>(
      "command_topic", "/forward_position_controller/commands");

    command_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(command_topic, 10);
    target_sub_ = create_subscription<geometry_msgs::msg::Point>(
      "/pen_target", 10,
      [this](const geometry_msgs::msg::Point & msg) {onTarget(msg);});

    if (limitMotion()) {
      // Position de départ des moteurs, lue dans /joint_states avant la première commande
      joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        [this](const sensor_msgs::msg::JointState & msg) {onJointState(msg);});
      timer_ = create_wall_timer(
        std::chrono::duration<double>(period_), [this]() {step();});
    }

    RCLCPP_INFO(
      get_logger(), "pen_controller prêt : /pen_target -> %s (%s)", command_topic.c_str(),
      limitMotion() ? "vitesse et accélération limitées" : "sans limitation du mouvement");
  }

private:
  bool limitMotion() const {return max_velocity_ > 0.0 && max_acceleration_ > 0.0;}

  void onTarget(const geometry_msgs::msg::Point & msg)
  {
    const fbk::PenPosition target{msg.x, msg.y};

    const auto q = fbk::inverseKinematics(target, geometry_);
    if (!q) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Point (%.4f, %.4f) m inatteignable : aucune commande envoyée.", target.x, target.y);
      return;
    }

    if (q->q1 < q1_min_ || q->q1 > q1_max_ || q->q4 < q4_min_ || q->q4 > q4_max_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Point (%.4f, %.4f) m : angles (q1=%.3f, q4=%.3f) rad hors débattements, "
        "aucune commande envoyée.", target.x, target.y, q->q1, q->q4);
      return;
    }

    const double clearance = armClearance(target, *q);
    if (clearance < min_arm_distance_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Point (%.4f, %.4f) m : les bras passent à %.1f mm l'un de l'autre (minimum %.1f mm), "
        "aucune commande envoyée.", target.x, target.y, 1000.0 * clearance,
        1000.0 * min_arm_distance_);
      return;
    }

    if (!limitMotion()) {
      publish(q->q1, q->q4);
      return;
    }
    goal_q1_ = q->q1;
    goal_q4_ = q->q4;
    has_goal_ = true;
  }

  // Plus petite distance (m) entre deux bras non articulés ensemble :
  // bras gauche A1A2 / avant-bras droit A3A4, bras gauche / bras droit A4A5,
  // avant-bras gauche (triangle A2, A3, stylo) / bras droit.
  double armClearance(const fbk::PenPosition & pen, const fbk::JointAngles & q) const
  {
    const auto & g = geometry_;
    const Vec2 a1{0.0, 0.0};
    const Vec2 a5{g.l0, 0.0};
    const Vec2 a2{g.l1 * std::cos(q.q1), g.l1 * std::sin(q.q1)};
    const Vec2 a4{g.l0 + g.l4 * std::cos(q.q4), g.l4 * std::sin(q.q4)};
    const Vec2 p{pen.x, pen.y};
    const double theta2 =
      std::atan2(p.y - a2.y, p.x - a2.x) - std::atan2(g.pen_dy, g.l2 + g.pen_dx);
    const Vec2 a3{a2.x + g.l2 * std::cos(theta2), a2.y + g.l2 * std::sin(theta2)};
    return std::min(
      {segmentDistance(a1, a2, a3, a4), segmentDistance(a1, a2, a4, a5),
        segmentDistance(a2, a3, a4, a5), segmentDistance(a2, p, a4, a5),
        segmentDistance(a3, p, a4, a5)});
  }

  void onJointState(const sensor_msgs::msg::JointState & msg)
  {
    for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
      if (msg.name[i] == "joint_q1") {
        state_q1_ = msg.position[i];
        has_state_q1_ = true;
      } else if (msg.name[i] == "joint_q4") {
        state_q4_ = msg.position[i];
        has_state_q4_ = true;
      }
    }
  }

  // Appelé toutes les T secondes quand le mouvement est limité
  void step()
  {
    if (!has_goal_) {
      return;
    }
    if (!started_) {
      // Départ du repos : depuis /joint_states si on le connaît, sinon directement la cible
      const bool known = has_state_q1_ && has_state_q4_;
      j1_.q = known ? state_q1_ : goal_q1_;
      j4_.q = known ? state_q4_ : goal_q4_;
      started_ = true;
      if (!known) {
        publish(j1_.q, j4_.q);
        return;
      }
    }
    // Immobile sur la cible : on renvoie la même position (maintien), sinon on avance d'un pas
    if (!(j1_.atRest(goal_q1_) && j4_.atRest(goal_q4_))) {
      const double max_step = max_velocity_ * period_;
      const double max_change = max_acceleration_ * period_ * period_;
      j1_.advance(goal_q1_, max_step, max_change);
      j4_.advance(goal_q4_, max_step, max_change);
    }
    publish(j1_.q, j4_.q);
  }

  void publish(double q1, double q4)
  {
    std_msgs::msg::Float64MultiArray cmd;
    cmd.data = {q1, q4};
    command_pub_->publish(cmd);
  }

  fbk::Geometry geometry_{};
  double q1_min_, q1_max_, q4_min_, q4_max_;
  double min_arm_distance_;
  double max_velocity_, max_acceleration_, period_;

  // Cible et état des moteurs (mouvement limité)
  bool has_goal_ = false;
  double goal_q1_ = 0.0, goal_q4_ = 0.0;
  bool has_state_q1_ = false, has_state_q4_ = false;
  double state_q1_ = 0.0, state_q4_ = 0.0;
  bool started_ = false;
  LimitedJoint j1_, j4_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr target_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PenController>());
  rclcpp::shutdown();
  return 0;
}
