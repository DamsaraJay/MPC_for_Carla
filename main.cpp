// Minimal CARLA 0.9.16 C++ client: a synchronous-mode control loop.
//
// This is the skeleton for any controller work against CARLA:
//   * this client owns the simulation clock (it alone calls world.Tick())
//   * fixed timestep, so runs are reproducible
//   * episode settings are always restored, even on an exception
//   * the spectator camera chases the vehicle, so you can watch it
//
// Usage: hello_carla [host] [port]      (defaults 127.0.0.1 2000)

#include <carla/client/ActorBlueprint.h>
#include <carla/client/BlueprintLibrary.h>
#include <carla/client/Client.h>
#include <carla/client/Map.h>
#include <carla/client/Vehicle.h>
#include <carla/client/World.h>
#include <carla/geom/Transform.h>
#include <carla/rpc/EpisodeSettings.h>
#include <carla/client/Sensor.h>
#include <carla/sensor/data/Image.h>
#include <carla/sensor/data/IMUMeasurement.h>
#include <carla/sensor/data/LidarMeasurement.h>
#include <qpOASES.hpp>

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <limits>
#include <algorithm>
#include <cstring>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <mutex>
#include <Eigen/Dense>
#include <opencv2/imgproc.hpp>
#include <unsupported/Eigen/Splines>
#include <boost/asio.hpp>

#include "EKF.h"
#include "mpc.h"
#include "hil_msgs.h"

namespace cc = carla::client;
namespace cg = carla::geom;
namespace csd = carla::sensor::data;
using namespace std::chrono_literals;
using Splined2d = Eigen::Spline<double, 2>;

using boost::asio::ip::udp;
using Clock = std::chrono::steady_clock;

const Eigen::Matrix2d A = (Eigen::Matrix2d() << 1, 0.05, 0, 1).finished();
const Eigen::Vector2d B = (Eigen::Vector2d() << 0.00125, 0.05).finished(); 
const Eigen::RowVector2d C = (Eigen::RowVector2d() << 1, 0).finished();  
const Eigen::Matrix2d Q = (Eigen::Matrix2d() << 0.001, 0, 0, 0.001).finished();  
const double R = 0.01;
const Eigen::Matrix2d P0 = (Eigen::Matrix2d() << 0.01, 0, 0, 0.01).finished(); 

constexpr double pi = 3.14159265358979323846;

Eigen::MatrixXd A_mat, B_mat;
Eigen::VectorXd C_vec;

double pos_est, vel_est;
double acc_x = 0;




Eigen::MatrixXd matA = (Eigen::Matrix2d() << 1, 0.05, 0, 1).finished();

namespace {

constexpr double kFixedDeltaSeconds = 0.05;  // 20 Hz
constexpr int kSteps = 5000;                  // 30 s of simulated time
constexpr float kPi = 3.14159265f;
constexpr char kWindowName[] = "carla camera";
constexpr char Depth_window[] = "Carla Depth camera";
constexpr char CenterWindowName[] = "center of road";
constexpr char drivable_area[] = "Drivable aaera with seg";
constexpr int kEscKey = 27;


// In synchronous mode the server advances only when we tick, so the loop would
// otherwise run as fast as the machine allows and 30 s of simulation would fly
// past in a couple of seconds. Pace it to wall-clock so a human can watch.
// Drop this (and the <thread> include) when you want it to run flat out.
constexpr bool kRealTimePacing = true;

// Restores episode settings on scope exit. Without this, an early return or
// exception leaves the *server* stuck in synchronous mode, waiting forever for
// a tick that will never come -- which presents later as a frozen simulator.
class SettingsGuard {
 public:
  SettingsGuard(cc::World &world, carla::rpc::EpisodeSettings original)
      : world_(world), original_(std::move(original)) {}
  ~SettingsGuard() {
    try {
      world_.ApplySettings(original_, 10s);
    } catch (...) {  // never throw from a destructor
    }
  }
  SettingsGuard(const SettingsGuard &) = delete;
  SettingsGuard &operator=(const SettingsGuard &) = delete;

 private:
  cc::World &world_;
  carla::rpc::EpisodeSettings original_;
};

// Places the spectator behind and above the vehicle, looking along its heading.
cg::Transform ChaseCamera(const cg::Transform &target) {
  const float yaw_rad = target.rotation.yaw * kPi / 180.0f;
  cg::Transform cam;
  cam.location = target.location;
  cam.location.x -= 8.0f * std::cos(yaw_rad);
  cam.location.y -= 8.0f * std::sin(yaw_rad);
  cam.location.z += 4.0f;
  cam.rotation.yaw = target.rotation.yaw;
  cam.rotation.pitch = -15.0f;
  return cam;
}

class vehicleDynamics {
public:
  vehicleDynamics(const double Ts, double delta, double a, const Eigen::Vector4d& x0, const double L):
  x_(x0(0)), y_(x0(1)), theta_(x0(2)), v_(x0(3)), L_(L), Ts_(Ts) 
  {}
  Eigen::Vector2d output;
  Eigen::Vector2d integrateEuler(double delta, double acc){
    x_ = x_ + Ts_*v_*std::cos(theta_);
    y_ = y_ + Ts_*v_*std::sin(theta_);
    theta_ = theta_ + Ts_/L_*std::tan(delta);
    v_ = v_ + Ts_*acc;
    output << x_, y_, theta_, v_;
    return output;
  };
  
private:
  double x_, y_, theta_, v_, L_, Ts_;

};

// Single-slot handoff of the newest camera frame from the sensor thread to the
// main thread. The mutex is held just long enough to move a shared pointer,
// never while an image is drawn -- that is what keeps it cheap.
template <typename T>
class LatestSample {
 public:
  /// Called on a LibCarla worker thread. Overwrites any frame not yet shown;
  /// dropping stale frames is exactly what a live preview wants.
  void Put(carla::SharedPtr<T> sample) {
    std::lock_guard<std::mutex> lock(mutex_);
    sample_ = std::move(sample);
  }

  /// Called on the main thread. Empties the slot, so a null return means
  /// "nothing new arrived since the last call".
  carla::SharedPtr<T> Take() {
    carla::SharedPtr<T> sample;
    std::lock_guard<std::mutex> lock(mutex_);
    sample.swap(sample_);  
    return sample;
  }

 private:
  std::mutex mutex_;
  carla::SharedPtr<T> sample_;
};

// Draws one frame. Main thread only: an OpenCV window belongs to the thread
// that created it.
void ShowFrame(csd::Image &image) {
  // carla's Color is a packed 4-byte BGRA struct, bit-identical to CV_8UC4, so
  // the Mat wraps the buffer with no conversion. It does NOT own those pixels:
  // the caller must keep the image alive while the Mat is in use.
  const cv::Mat frame(static_cast<int>(image.GetHeight()),
                      static_cast<int>(image.GetWidth()), CV_8UC4,
                      image.data());
  cv::imshow(kWindowName, frame);
}



void find_center(csd::Image &image){
  const cv::Mat frame(static_cast<int>(image.GetHeight()), 
                      static_cast<int>(image.GetWidth()), CV_8UC4,
                    image.data()); 
  int h = static_cast<int>(image.GetHeight());
  int w = static_cast<int>(image.GetWidth());
  cv::Rect roi(0, static_cast<int>(0.4*h), w, static_cast<int>(0.4*h));
  cv::Mat bottom = frame(roi);
  cv::Mat labels, reduced;
  cv::extractChannel(bottom, labels, 2);
  cv::Mat road_mask = (labels == 1);
  cv::Mat lines_mask = (labels == 24);
  cv::imshow(CenterWindowName, lines_mask);

  cv::reduce(lines_mask, reduced, 0, cv::REDUCE_SUM, CV_32S);
  double left_y, right_y, max_val;
  cv::Mat left_half = reduced.colRange(0, w/2);
  cv::Mat right_half = reduced.colRange(w/2, w);
  cv::Point max_loc;
  cv::minMaxLoc(left_half, nullptr,  &max_val, nullptr, &max_loc);
  left_y = max_loc.x;
  cv::minMaxLoc(right_half, nullptr,  &max_val, nullptr, &max_loc);
  right_y = max_loc.x + w/2;
  double center = (left_y + right_y)/2;
  

}
}  // namespace

Eigen::Vector4d PlantStep(const Eigen::Vector4d &s, const Eigen::Vector2d &u,
                          const mpc::MpcParams &p) {
  Eigen::Vector4d n;
  n(0) = s(0) + p.dt * s(3) * std::cos(s(2));
  n(1) = s(1) + p.dt * s(3) * std::sin(s(2));
  n(2) = s(2) + p.dt * s(3) / p.L * std::tan(u(0));
  n(3) = s(3) + p.dt * u(1);
  return n;
}

class planner_drive{
  public:
    
    planner_drive(int heigth, int width):
    h_(heigth), w_(width)
    {}

    void get_frame(csd::Image &cam_seg, csd::Image &cam_depth, int f, int cx, int cy){
      cv::Mat frame_depth(h_, w_, CV_8UC4, cam_depth.data());
      cv::Mat frame_seg(h_, w_, CV_8UC4, cam_seg.data());
      cv::Rect roi(0, static_cast<int>(0.4*h_), w_, static_cast<int>(0.4*h_));
      cv::Mat bottom = frame_seg(roi);
      cv::Mat labels, reduced;
      cv::extractChannel(bottom, labels, 2);
      cv::Mat road_mask = (labels == 1);
      cv::Mat drivable_mask = (labels == 24) | (labels == 1);
      // cv::imshow(drivable_area, drivable_mask);

      cv::Mat occupancy_2D = cv::Mat::zeros(200, 50, CV_8UC1);

      const cg::Transform &T = cam_depth.GetSensorTransform();
      cv::Mat mat_depth(h_, w_, CV_32FC1);
      for (int i=0; i<h_; ++i){
        for (int j=0; j<w_; ++j){
            int idx = i*w_ + j;
            auto &pix = cam_depth.at(idx);
            auto depth_val = 1000 * (pix.r + pix.g*256.f + pix.b*65536.f) / 16777215.f;
            mat_depth.at<float>(i,j)=1000 * (pix.r + pix.g*256.f + pix.b*65536.f) / 16777215.f;
            float X = depth_val;
            float Y = (j - cx)*depth_val/ f;
            float Z = -(i - cy)*depth_val / f;
            cg::Location cam_XYZ{static_cast<float>(X), 
                                static_cast<float>(Y), 
                                static_cast<float>(Z)};
            T.TransformPoint(cam_XYZ); 
            auto tag = cam_seg.at(idx).r;
            int discrete_depth_val = std::round(depth_val/0.2);
            int col = 25 + floor(Y/0.2);
            int row = 199-floor(X/0.2);
            if ((tag == 1 || tag == 24) && (depth_val < 40.0) && row >= 0 && row < 200 && col >= 0 && col < 50){
              occupancy_2D.at<unsigned char>(row, col) = 255;
            }
        }
      }
      cv::Mat big;
      cv::resize(occupancy_2D, big, cv::Size(), 4, 4, cv::INTER_NEAREST);
      cv::imshow(drivable_area, big);
      // cv::imshow(drivable_area, occupancy_2D);


      
       
      
      cv::Mat viz;
      cv::min(mat_depth, 50.0, viz);
      viz.convertTo(viz, CV_8UC1, 255.0/50.0 );
      cv::imshow(Depth_window, viz);

};    
  private:
    int h_, w_;


};

void Linearize(const Eigen::Vector4d &xb, const Eigen::Vector2d &ub,
               const mpc::MpcParams &p, Eigen::MatrixXd &A, Eigen::MatrixXd &B,
               Eigen::VectorXd &c) {
  const double th = xb(2), v = xb(3), d = ub(0);
  const double cd = std::cos(d);
  A = Eigen::MatrixXd::Identity(mpc::kNx, mpc::kNx);
  A(0, 2) = -p.dt * v * std::sin(th);
  A(0, 3) = p.dt * std::cos(th);
  A(1, 2) = p.dt * v * std::cos(th);
  A(1, 3) = p.dt * std::sin(th);
  A(2, 3) = p.dt * std::tan(d) / p.L;
  B = Eigen::MatrixXd::Zero(mpc::kNx, mpc::kNu);
  B(2, 0) = p.dt * v / (p.L * cd * cd);
  B(3, 1) = p.dt;
  c = PlantStep(xb, ub, p) - A * xb - B * ub;
}

template <typename T>
constexpr inline auto SQR(T x) {
  return x*x;
}




int main(int argc, char *argv[]) {
  const std::string host = (argc > 1) ? argv[1] : "127.0.0.1";
  const uint16_t port =
      (argc > 2) ? static_cast<uint16_t>(std::stoi(argv[2])) : uint16_t{2000};
  const std::string jetson_ip = (argc > 1) ? argv[1] : "192.168.55.1";
  try {
    boost::asio::io_context io;
    udp::socket sock(io, udp::endpoint(udp::v4(), 5001));
    const udp::endpoint jetson(boost::asio::ip::make_address(jetson_ip), 5000);


    cc::Client client(host, port);
    client.SetTimeout(15s);
    std::cout << "connected: client " << client.GetClientVersion()
              << " / server " << client.GetServerVersion() << '\n';
    cc::World world = client.LoadWorld("Town04");
    // cc::World world = client.GetWorld();
    const auto original_settings = world.GetSettings();
    SettingsGuard restore_on_exit(world, original_settings);

    auto settings = original_settings;
    settings.synchronous_mode = true;
    settings.fixed_delta_seconds = kFixedDeltaSeconds;
    world.ApplySettings(settings, 10s);
    std::cout << "synchronous mode on, dt = " << kFixedDeltaSeconds << " s\n";

    auto blueprint_library = world.GetBlueprintLibrary();
    auto library = blueprint_library->Filter("vehicle.tesla.model3");
    if (library->empty()) {
      library = blueprint_library->Filter("vehicle.*");
    }
    if (library->empty()) {
      throw std::runtime_error("no vehicle blueprints available");
    }

    const auto &blueprint = (*library)[0];
    auto map = world.GetMap();
    const auto spawn_points = world.GetMap()->GetRecommendedSpawnPoints();
    if (spawn_points.empty()) {
      throw std::runtime_error("map has no recommended spawn points");
    }




    auto actor = world.SpawnActor(blueprint, spawn_points[0]);
    auto vehicle = boost::static_pointer_cast<cc::Vehicle>(actor);
    std::cout << "spawned " << actor->GetDisplayId() << '\n';


    // Snap the view onto the car straight away, before the loop starts.
    auto spectator = world.GetSpectator();
    spectator->SetTransform(ChaseCamera(vehicle->GetTransform()));
    std::cout << "spectator now chasing the vehicle\n\n";


    // auto map = world.GetMap();
    auto start_x = spawn_points[0].location.x;
    auto start_y = spawn_points[0].location.y;

    int discrete_N = 1000;
    double len = 0.0;

    Eigen::MatrixXd reference_path(discrete_N,2);
    reference_path(0,0) = start_x;
    reference_path(0,1) = start_y;
    
    for (std::size_t i=1; i< discrete_N;  i++){
      len = len + 0.5;
      auto start_wp = map->GetWaypoint(spawn_points[0].location);
      auto position = start_wp->GetNext(len);
      auto val = position[0];
      const auto wp = val->GetTransform().location;
      reference_path(i, 0) = wp.x;
      reference_path(i, 1) = wp.y;
    };

    for (std::size_t i = 0; i < discrete_N; i++){
      double x_val = reference_path(i,0);
      double y_val = reference_path(i,1);

      std::cout << "target x = " << x_val << " " << "target y = " << y_val << "\n";
    };

    Eigen::VectorXd s(discrete_N);
    double u_val = 0;
    s(0) = 0;
    for (int i=0; i<discrete_N-1; i++){
      s(i+1) = s(i) + std::sqrt( SQR(reference_path(i+1,0)-reference_path(i,0))
                                         + SQR(reference_path(i+1,1)-reference_path(i,1)));
    }
    double L_total = s(discrete_N-1);
    double v_ref = 5; // 5 m/s
    Eigen::MatrixXd Ref_traj_vec(discrete_N, 4);
    Splined2d::KnotVectorType knots = (s / L_total).transpose().array();
    Splined2d spline = Eigen::SplineFitting<Splined2d>::Interpolate(reference_path.transpose(), 3, knots);
    double s_query = s(0);
    double s0 = s(0);
    mpc::MpcParams params;


    for (int i=0; i< s.size(); i++){
      auto p = spline(s_query/L_total);
      double x_val_ref = p(0);
      double y_val_ref = p(1);

      auto derivative_xy = spline.derivatives(s_query/L_total, 2);
      double theta_val_ref = std::atan2(derivative_xy(1,1), derivative_xy(0,1));

      Ref_traj_vec(i, 0) = x_val_ref;
      Ref_traj_vec(i, 1) = y_val_ref;
      Ref_traj_vec(i, 2) = theta_val_ref;
      Ref_traj_vec(i, 3) = v_ref;

      s_query = s0 + v_ref*params.dt*(i+1);
    
    }


  
    // ---- camera attached to the vehicle ----
    const auto *camera_def = blueprint_library->Find("sensor.camera.semantic_segmentation");
    if (camera_def == nullptr) {
      throw std::runtime_error("blueprint sensor.camera.semantic_segmentation not found");
    }

    // ---- depth camera attached to the vehicle ----
    const auto *depth_camera_def = blueprint_library->Find("sensor.camera.depth");
    if (depth_camera_def == nullptr) {
      throw std::runtime_error("blueprint sensor.camera.depth not found");
    }

    // ---- RGB camera attached to the vehicle (for viewing only) ----
    const auto *rgb_camera_def = blueprint_library->Find("sensor.camera.rgb");
    if (rgb_camera_def == nullptr) {
      throw std::runtime_error("blueprint sensor.camera.rgb not found");
    }

    // --- IMU attached to the car ----
    const auto *imu_def = blueprint_library->Find("sensor.other.imu");
    if (imu_def == nullptr) {
      throw std::runtime_error("blueprint sensor.other.imu not found");
    }

    // --- Lidar attached to the car ----
    const auto *lidar_def = blueprint_library->Find("sensor.lidar.ray_cast");
    if (lidar_def == nullptr) {
      throw std::runtime_error("blueprint sensor.other.lidar not found");
    }

    // Find() returns a const pointer and SetAttribute is non-const,
    // so configure a copy of the blueprint.
    cc::ActorBlueprint camera_bp = *camera_def;
    cc::ActorBlueprint imu_bp = *imu_def;
    cc::ActorBlueprint lidar_bp = *lidar_def;
    cc::ActorBlueprint depth_bp = *depth_camera_def;
    cc::ActorBlueprint rgb_bp = *rgb_camera_def;

    camera_bp.SetAttribute("image_size_x", "800");
    camera_bp.SetAttribute("image_size_y", "600");
    camera_bp.SetAttribute("sensor_tick", "0.0");  // one image per simulation frame
    imu_bp.SetAttribute("sensor_tick", "0.0"); 
    imu_bp.SetAttribute("noise_accel_stddev_x", "0.01"); 
    lidar_bp.SetAttribute("channels", "32"); 
    lidar_bp.SetAttribute("range", "50"); 
    lidar_bp.SetAttribute("points_per_second", "300000"); 
    lidar_bp.SetAttribute("rotation_frequency", "20");
    lidar_bp.SetAttribute("upper_fov", "10");
    lidar_bp.SetAttribute("lower_fov", "-30");    
    depth_bp.SetAttribute("image_size_x", "800");
    depth_bp.SetAttribute("image_size_y", "600");
    depth_bp.SetAttribute("fov", "90");
    // Same size and FOV as the other two cameras, so the pixels line up.
    rgb_bp.SetAttribute("image_size_x", "800");
    rgb_bp.SetAttribute("image_size_y", "600");
    rgb_bp.SetAttribute("fov", "90");


    // Relative to the vehicle: 1.5 m forward, 1.4 m up, looking ahead.
    const cg::Transform camera_transform{
        cg::Location{1.5f, 0.0f, 1.4f},
        cg::Rotation{0.0f, 0.0f, 0.0f}};  // pitch, yaw, roll
    const cg::Transform imu_transform{
        cg::Location{0.0f, 0.0f, 0.0f},
        cg::Rotation{0.0f, 0.0f, 0.0f}};  // pitch, yaw, roll
    const cg::Transform lidar_transform{
        cg::Location{0.0f, 0.0f, 2.0f},
        cg::Rotation{0.0f, 0.0f, 0.0f}};  // pitch, yaw, roll

    auto cam_actor = world.SpawnActor(camera_bp, camera_transform, actor.get());
    auto depth_actor = world.SpawnActor(depth_bp, camera_transform, actor.get());
    auto rgb_actor = world.SpawnActor(rgb_bp, camera_transform, actor.get());
    auto imu_actor = world.SpawnActor(imu_bp, imu_transform, actor.get());
    auto lidar_actor = world.SpawnActor(lidar_bp, lidar_transform, actor.get());
    auto camera = boost::static_pointer_cast<cc::Sensor>(cam_actor);
    std::cout << "spawned " << cam_actor->GetDisplayId() << " on the vehicle\n";

    auto lidar = boost::static_pointer_cast<cc::Sensor>(lidar_actor);
    std::cout << "spawned " << lidar_actor->GetDisplayId() << " on the vehicle\n";    

    auto imu = boost::static_pointer_cast<cc::Sensor>(imu_actor);
    std::cout << "spawned " << imu_actor->GetDisplayId() << " on the vehicle\n";

    auto depth = boost::static_pointer_cast<cc::Sensor>(depth_actor);
    std::cout << "spawned " << depth_actor->GetDisplayId() << " on the vehilce\n";

    auto rgb_cam = boost::static_pointer_cast<cc::Sensor>(rgb_actor);
    std::cout << "spawned " << rgb_actor->GetDisplayId() << " on the vehicle\n";


    // The slot the sensor thread writes into and the loop reads from. The
    // lambda captures a *copy* of the shared_ptr, so the store cannot die while
    // the sensor might still call back.
    auto frame_store = std::make_shared<LatestSample<csd::Image>>();
    camera->Listen([frame_store](carla::SharedPtr<carla::sensor::SensorData> data) {
      // An exception escaping here would terminate the process: this runs on a
      // LibCarla worker thread, not inside main's try/catch.
      try {
        frame_store->Put(boost::static_pointer_cast<csd::Image>(data));
      } catch (...) {
      }
    });
    auto imu_store = std::make_shared<LatestSample<csd::IMUMeasurement>>();
    imu->Listen([imu_store](carla::SharedPtr<carla::sensor::SensorData> data) {
      try {
        imu_store->Put(boost::static_pointer_cast<csd::IMUMeasurement>(data));
      } catch (...) {
      }
    });
    auto lidar_store = std::make_shared<LatestSample<csd::LidarMeasurement>>();
    lidar->Listen([lidar_store](carla::SharedPtr<carla::sensor::SensorData> data) {
      try {
        lidar_store->Put(boost::static_pointer_cast<csd::LidarMeasurement>(data));
      } catch (...) {
      }
    });
    auto depth_store = std::make_shared<LatestSample<csd::Image>>();
    depth->Listen([depth_store](carla::SharedPtr<carla::sensor::SensorData> data) {
      try {
        depth_store->Put(boost::static_pointer_cast<csd::Image>(data));
      } catch (...) {
      }
    });
    auto rgb_store = std::make_shared<LatestSample<csd::Image>>();
    rgb_cam->Listen([rgb_store](carla::SharedPtr<carla::sensor::SensorData> data) {
      try {
        rgb_store->Put(boost::static_pointer_cast<csd::Image>(data));
      } catch (...) {
      }
    });


    world.Tick(10s);
    int frames_shown = 0;
    int frames_depth = 0;
    auto next_frame = std::chrono::steady_clock::now();
    const auto frame_period = std::chrono::duration_cast<
        std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(kFixedDeltaSeconds));

    const auto start = vehicle->GetLocation();
    double pos_x = static_cast<double>(start.x);
    double pos_y = static_cast<double>(start.y);
    const auto tf0 = vehicle->GetTransform();
    double pos_yaw = static_cast<double>(tf0.rotation.yaw);
    const auto vel0 = vehicle->GetVelocity();
    double speed = static_cast<double>(vel0.x);

    mpc::LtvMpc mpc_controller(params);
    int N = mpc_controller.Horizon();

    Eigen::VectorXd ref_traj(4*N);
    auto max_st = vehicle->GetPhysicsControl().wheels[0].max_steer_angle;
    float const max_steering = max_st * pi / 180.0;
    std::cout << "max steering: " << max_steering;
    auto max_throttle = vehicle->GetPhysicsControl().wheels[0].max_brake_torque;

    Eigen::Vector4d x0;
    Eigen::Vector2d u0;
    Eigen::Vector4d c;
    x0 << pos_x, pos_y, pos_yaw*pi/180, speed;
    u0 << 0 , 0;

    planner_drive Planner(600, 800);
    
    std::cout << "entering control loop\n";
    std::cout << std::fixed << std::setprecision(2);

    float f  = 800 / (2 * tan(90 * pi / 360));
    

    // ---- HIL deadline handling ----
    // The Jetson's reply must arrive within kDeadlineMs of sending the state,
    // otherwise the last good command (u0) is held. 40 of the 50 ms step,
    // leaving time for ApplyControl + Tick.
    constexpr double kDeadlineMs = 40.0;
    constexpr int kMaxConsecutiveMissed = 10;  // 0.5 s without a command -> brake
    int missed = 0;              // steps without a valid reply in time
    int stale = 0;               // late replies of earlier steps, discarded
    int consecutive_missed = 0;
    std::vector<double> latencies_ms;  // round trip of every good reply
    latencies_ms.reserve(kSteps);

    int last_i = 0;
    for (int step = 0; step < kSteps; ++step) {
      std::uint32_t seq = step;

      const int search_end = std::min(last_i + 40, discrete_N - 1);   // look ≤ 20 m ahead
      int best_i = last_i;
      double best_d2 = std::numeric_limits<double>::max();
      for (int i = last_i; i <= search_end; ++i) {
        const double dx = reference_path(i, 0) - x0(0);
        const double dy = reference_path(i, 1) - x0(1);
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) { best_d2 = d2; best_i = i; }
      }
      last_i = best_i;
      const double s_car = s(best_i);
      double s_k = s_car;
      const double v_start = std::max(speed, 2.0);
      for (int k = 0; k < N; ++k) {
        // speed for this step: ramp up from the current speed, but never above v_ref
        
        const double v_k = std::min(v_ref, v_start + 1.5 * params.dt * (k + 1));
        s_k = std::min(s_k + v_k * params.dt, L_total);      // advance, never past the end
        const double t_k = s_k / L_total;                     // spline parameter in [0, 1]

        auto d = spline.derivatives(t_k, 1);                  // value + 1st derivative
        double th = std::atan2(d(1, 1), d(0, 1));
        while (th - x0(2) >  pi) th -= 2.0 * pi;              // unwrap near the car's heading
        while (th - x0(2) < -pi) th += 2.0 * pi;

        ref_traj.segment(4 * k, 4) << d(0, 0), d(1, 0), th, v_k;
      }

      StateMsg state{};  // {} sets every field to zero first 
      state.magic = kStateMagic;
      state.seq = seq;
      state.x[0] = x0[0];  // changes with every message
      state.x[1] = x0[1];
      state.x[2] = x0[2];
      state.x[3] = x0[3];
      state.u_applied[0] = u0[0];
      state.u_applied[1] = u0[1];
      std::memcpy(state.ref, ref_traj.data(), sizeof(state.ref));
      const auto t0 = std::chrono::steady_clock::now();
      sock.send_to(boost::asio::buffer(&state, sizeof(state)), jetson);

      // Linearize(x0, u0, params, A_mat, B_mat, C_vec);
      // mpc::MatSeq A_seq(N, A_mat);
      // mpc::MatSeq B_seq(N, B_mat);
      // mpc::VecSeq C_seq(N, C_vec);
      // u0 = mpc_controller.Solve(x0, ref_traj, A_seq, B_seq, C_seq, u0);

      cc::Vehicle::Control control;
      // float throt = u0(1)/3;
      // float steering = u0(0)/max_steering;

      // ---- wait for the reply to THIS step, but never past the deadline ----
      char buf[2048];
      udp::endpoint sender;
      CommandMsg cmd;
      bool got = false;
      double ms = 0.0;
      while (true) {
        ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        const double remaining = kDeadlineMs - ms;
        if (remaining < 1.0) break;  // deadline passed

        // Windows-only: SO_RCVTIMEO makes the blocking receive give up after
        // `remaining` ms. Set again every pass so stale packets cannot stretch
        // the total wait beyond the deadline. (Asio ignores it on Linux.)
        DWORD timeout_ms = static_cast<DWORD>(remaining);
        ::setsockopt(sock.native_handle(), SOL_SOCKET, SO_RCVTIMEO,
                     reinterpret_cast<const char *>(&timeout_ms), sizeof(timeout_ms));

        // error_code overload: a timeout must not throw out of main.
        boost::system::error_code ec;
        const std::size_t n = sock.receive_from(boost::asio::buffer(buf), sender, 0, ec);
        if (ec) break;  // timed out, or 10054 if the Jetson program is not running

        // Never trust bytes from the network: check the size before copying.
        if (n != sizeof(cmd)) continue;
        // memcpy, not a pointer cast: buf is not guaranteed to be aligned for doubles.
        std::memcpy(&cmd, buf, sizeof(cmd));
        if (cmd.magic != kCommandMagic) continue;  // not our message
        if (cmd.seq != seq) { ++stale; continue; } // late reply of an earlier step
        got = true;
        break;
      }
      // Decide on our own clock, not on whether a timeout fired: Windows
      // timers are coarse (~15 ms), so a reply can slip in a little late.
      if (got && ms > kDeadlineMs) got = false;

      if (got) {
        u0 << cmd.u[0], cmd.u[1];  // physical units: rad, m/s^2
        consecutive_missed = 0;
        latencies_ms.push_back(ms);
      } else {
        // u0 unchanged: hold the last good command, like a real ECU would.
        ++missed;
        ++consecutive_missed;
      }

      // ---- u0 (rad, m/s^2) -> CARLA control (normalised) ----
      float steering = static_cast<float>(u0(0));  // [rad], for the log
      float throt = static_cast<float>(u0(1));     // [m/s^2], for the log
      if (consecutive_missed > kMaxConsecutiveMissed) {
        // Failsafe: no command for too long, holding is no longer safe.
        control.steer = 0.0f;
        control.throttle = 0.0f;
        control.brake = 1.0f;
      } else {
        control.steer = std::max(-1.0f, std::min(1.0f, steering / max_steering));
        if (throt >= 0.0f) {
          control.throttle = std::min(1.0f, throt / 3.0f);
          control.brake = 0.0f;
        } else {
          control.throttle = 0.0f;
          control.brake = std::min(1.0f, -throt / 8.0f);  // brake must be positive
        }
      }
      vehicle->ApplyControl(control);

      world.Tick(10s);      
      const auto vel = vehicle->GetVelocity();
      speed = std::sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z);
      const auto tf = vehicle->GetTransform();

      double pos_x = static_cast<double>(vehicle->GetLocation().x);
      double pos_y = static_cast<double>(vehicle->GetLocation().y);
      double pos_yaw = tf.rotation.yaw;
      x0 << pos_x, pos_y, pos_yaw*pi/180, speed;

      spectator->SetTransform(ChaseCamera(tf));

      if (auto image_rgb = rgb_store->Take()) {
        ShowFrame(*image_rgb);
      }
      if (auto image_seg= frame_store->Take()) {
        if (auto image_depth = depth_store->Take()){
        find_center(*image_seg);
        Planner.get_frame(*image_seg, *image_depth, f, 400, 300);
        ++frames_shown;
        ++frames_depth;
        }
      }

      if (cv::waitKey(1) == kEscKey) {
        std::cout << "\nesc pressed\n";
        break;
      }     

      if (step % 20 == 0) {
        std::cout << "t=" << step * kFixedDeltaSeconds << "s"
                  << "  pos=(" << tf.location.x << ", " << tf.location.y << ")"
                  << "  yaw=" << tf.rotation.yaw << "  speed=" << speed
                  << " est vel = " << vel_est 
                  << " steering = " <<  steering
                  << " throttle = " << throt
                  << "\n";
      }

      if (kRealTimePacing) {
        next_frame += frame_period;
        std::this_thread::sleep_until(next_frame);
      }
    }





    // ---- HIL timing report ----
    {
      const std::size_t good = latencies_ms.size();
      std::cout << "\nHIL: " << good << " replies in time, " << missed
                << " missed (deadline " << kDeadlineMs << " ms), " << stale
                << " stale discarded\n";
      if (good > 0) {
        double sum = 0.0, worst = 0.0;
        for (double v : latencies_ms) { sum += v; worst = std::max(worst, v); }
        std::cout << "HIL latency: mean " << sum / good << " ms, max " << worst << " ms\n";
      }
    }

    std::cout << "\ndestroying actor\n";
    camera->Stop();
    camera->Destroy();
    rgb_cam->Stop();
    rgb_cam->Destroy();
    imu->Stop();
    imu->Destroy();
    lidar->Stop();
    lidar->Destroy();    
    vehicle->Destroy();
    cv::destroyAllWindows();
    return 0;

  } catch (const std::exception &e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
}
