// Standalone regression for the production gravity-constrained PnP solver.
#include "armor_detector/pnp_solver.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <tf2/LinearMath/Matrix3x3.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <vector>

namespace
{
constexpr double rad = CV_PI / 180.0;
unsigned checks = 0;
void require(bool condition, const char * message)
{
  ++checks;
  if (!condition) {std::cerr << message << '\n'; std::exit(1);}
}

cv::Matx33d rotation(double yaw, double pitch, double roll)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cr = std::cos(roll), sr = std::sin(roll);
  return cv::Matx33d(c,-s,0, s,c,0, 0,0,1) *
         cv::Matx33d(cp,0,sp, 0,1,0, -sp,0,cp) *
         cv::Matx33d(1,0,0, 0,cr,-sr, 0,sr,cr);
}

// Same getRPY convention as Tracker::orientationToYaw, before angle unwrapping.
double trackerYaw(
  const cv::Matx33d & odom_to_camera, const cv::Mat & rvec,
  double * pitch_out = nullptr, double * roll_out = nullptr)
{
  cv::Mat r;
  cv::Rodrigues(rvec, r);
  cv::Matx33d camera_armor;
  for (int i=0; i<3; ++i) for (int j=0; j<3; ++j) {
    camera_armor(i,j)=r.at<double>(i,j);
  }
  const cv::Matx33d m = odom_to_camera.t()*camera_armor;
  tf2::Matrix3x3 tf(m(0,0),m(0,1),m(0,2),m(1,0),m(1,1),m(1,2),m(2,0),m(2,1),m(2,2));
  double roll, pitch, yaw;
  tf.getRPY(roll,pitch,yaw);
  if (pitch_out) {*pitch_out=pitch;}
  if (roll_out) {*roll_out=roll;}
  return yaw;
}

const std::array<double,9> intrinsics = {{1774.223036,0,740.431218,
  0,1772.694834,569.488977, 0,0,1}};
const std::vector<double> distortion = {-0.134265,0.143253,0.002130,-0.000347,0};
const cv::Matx33d optical_from_gimbal(0,-1,0, 0,0,-1, 1,0,0);

rm_auto_aim::Armor projectArmor(
  double yaw, double pitch, const cv::Vec3d & center,
  const cv::Matx33d & odom_to_camera, bool large, bool outpost,
  cv::Mat & true_rvec, cv::Mat & true_tvec)
{
  const double w = large ? 0.225 : 0.135, h = 0.055;
  std::vector<cv::Point3f> model = {{0,float(w/2),float(-h/2)},
    {0,float(w/2),float(h/2)}, {0,float(-w/2),float(h/2)},
    {0,float(-w/2),float(-h/2)}};
  cv::Rodrigues(cv::Mat(odom_to_camera*rotation(yaw,pitch,0)),true_rvec);
  true_tvec=cv::Mat(odom_to_camera*center).clone();
  std::vector<cv::Point2f> pixels;
  cv::projectPoints(model,true_rvec,true_tvec,cv::Mat(intrinsics).reshape(1,3),
    distortion,pixels);
  rm_auto_aim::Armor armor{};
  armor.type=large ? rm_auto_aim::ArmorType::LARGE : rm_auto_aim::ArmorType::SMALL;
  armor.number=outpost ? "outpost" : "5";
  armor.left_light.bottom=pixels[0]; armor.left_light.top=pixels[1];
  armor.right_light.top=pixels[2]; armor.right_light.bottom=pixels[3];
  return armor;
}
}  // namespace

int main()
{
  rm_auto_aim::PnPSolver solver(intrinsics,distortion);
  // Exact ink landmarks verify joint translation/yaw with the same gravity TF
  // used in the live node; LED fixtures below keep exercising the old solver.
  for (double yaw : {-50.,-25.,0.,25.,50.}) {
    const cv::Matx33d camera=optical_from_gimbal*rotation(.1,-.06,-.05).t();
    rm_auto_aim::Armor sticker{}; sticker.sticker_pose=true; sticker.sticker_digit_height_m=.097;
    const auto model=rm_auto_aim::stickerModelPoints(.097);
    std::vector<cv::Point3d> object;for(const auto &p:model)object.emplace_back(p[0],p[1],p[2]);
    cv::Mat expected_r;cv::Rodrigues(cv::Mat(camera*rotation(yaw*rad,15*rad,0)),expected_r);
    cv::Vec3d expected_t=camera*cv::Vec3d(2.56,.2,.1);
    std::vector<cv::Point2d> image;cv::projectPoints(object,expected_r,expected_t,
      cv::Mat(intrinsics).reshape(1,3),distortion,image);
    for(int i=0;i<4;++i)sticker.sticker_points[i]=image[i];
    sticker.sticker_digit_rect=cv::boundingRect(std::vector<cv::Point2f>(image.begin(),image.end()));
    const std::vector<cv::Point3d> card={{0,.0675,-.0625},{0,.0675,.0625},
      {0,-.0675,.0625},{0,-.0675,-.0625}};
    cv::projectPoints(card,expected_r,expected_t,cv::Mat(intrinsics).reshape(1,3),distortion,image);
    sticker.left_light.bottom=image[0]; sticker.left_light.top=image[1];
    sticker.right_light.top=image[2]; sticker.right_light.bottom=image[3];
    cv::Mat r,t;require(solver.solvePnP(sticker,r,t,&camera),"Sticker pose rejected");
    require(std::abs(trackerYaw(camera,r)/rad-yaw)<.02,"Sticker yaw inaccurate");
    require(cv::norm(t-cv::Mat(expected_t))<.001,"Sticker metric translation inaccurate");
    cv::Matx33d invalid=camera; invalid(0,0)=NAN;
    require(!solver.solvePnP(sticker,r,t,&invalid),"Sticker accepted invalid gravity TF");
  }
  unsigned cases=0, accepted=0;
  double max_error=0, total_us=0;
  const std::array<std::array<double,2>,4> tilts = {{{{-20,-10}},{{-20,10}},
    {{20,-10}},{{20,10}}}};
  for (bool outpost : {false,true}) for (double yaw_deg : {-65.,-30.,0.,30.,65.}) {
    for (double distance : {1.5,2.3,4.,6.}) for (const auto & tilt : tilts) {
      const double pitch=(outpost ? -15 : 15)*rad;
      const cv::Matx33d odom_to_camera=optical_from_gimbal*
        rotation(12*rad,tilt[0]*rad,tilt[1]*rad).t();
      cv::Mat expected_r, expected_t;
      auto armor=projectArmor(yaw_deg*rad,pitch,{distance,0,0},odom_to_camera,
        false,outpost,expected_r,expected_t);
      cv::Mat raw_r, raw_t;
      require(solver.solvePnP(armor,raw_r,raw_t),"IPPE failed on a valid armor");
      // Seed the opposite physical tilt, as in the planar mirror ambiguity.
      // The observed corners and translation still come from the real model.
      cv::Mat mirrored;
      cv::Rodrigues(cv::Mat(odom_to_camera*rotation(-yaw_deg*rad,-pitch,0)),mirrored);
      const auto start=std::chrono::steady_clock::now();
      const bool optimized=solver.optimizeYawInOdom(armor,odom_to_camera,mirrored,expected_t);
      total_us+=std::chrono::duration<double,std::micro>(
        std::chrono::steady_clock::now()-start).count();
      accepted+=optimized;
      require(optimized,"Gravity prior did not correct the opposite-tilt branch");
      double optimized_pitch, optimized_roll;
      const double error=std::abs(std::remainder(
        trackerYaw(odom_to_camera,mirrored,&optimized_pitch,&optimized_roll)-yaw_deg*rad,
        2*CV_PI))/rad;
      max_error=std::max(max_error,error);
      require(error<0.5,"Optimized yaw disagrees with Tracker::orientationToYaw");
      require(std::abs(optimized_pitch-pitch)<1e-9 && std::abs(optimized_roll)<1e-9,
        "Optimized ground/outpost pitch or physical roll has the wrong sign");
      solver.optimizeYawInOdom(armor,odom_to_camera,raw_r,raw_t);
      require(std::abs(std::remainder(trackerYaw(odom_to_camera,raw_r)-yaw_deg*rad,
        2*CV_PI))/rad<0.5,"Refinement degraded a correct IPPE pose");
      const cv::Matx33d physical=rotation(yaw_deg*rad,pitch,0);
      require(outpost ? physical(2,0)>0 : physical(2,0)<0,
        "Physical pitch sign differs from the tracker armor model");
      ++cases;
    }
  }

  const cv::Matx33d camera=optical_from_gimbal*rotation(0,20*rad,10*rad).t();
  cv::Mat r,t;
  auto noisy=projectArmor(30*rad,15*rad,{6,0,0},camera,false,false,r,t);
  // Fixed subpixel corner noise: IPPE selects yaw=-30.36deg instead of +30deg.
  // Keep the real IPPE translation; do not seed an artificial wrong pose here.
  const std::array<cv::Point2f,4> noise = {{{0.1553955078f,-0.2458229065f},
    {-0.02679443359f,-0.02179336548f},{-0.006286621094f,-0.04772949219f},
    {0.01953125f,0.02758789062f}}};
  noisy.left_light.bottom+=noise[0]; noisy.left_light.top+=noise[1];
  noisy.right_light.top+=noise[2]; noisy.right_light.bottom+=noise[3];
  require(solver.solvePnP(noisy,r,t),"IPPE failed on noisy corners");
  const double raw_noisy_yaw=trackerYaw(camera,r)/rad;
  require(raw_noisy_yaw<0,"Noise fixture no longer exercises IPPE's wrong-sign branch");
  const cv::Mat raw_translation=t.clone();
  require(solver.optimizeYawInOdom(noisy,camera,r,t),"Noisy mirror branch was not corrected");
  const double corrected_yaw=trackerYaw(camera,r)/rad;
  require(std::abs(corrected_yaw-30)<0.5 && cv::norm(t-raw_translation)==0,
    "Noisy IPPE yaw recovery exceeded 0.5deg or changed translation");

  auto armor=projectArmor(30*rad,15*rad,{2.3,0,0},camera,true,false,r,t);
  require(solver.optimizeYawInOdom(armor,camera,r,t) ||
    std::abs(trackerYaw(camera,r)/rad-30)<0.01,"Large armor pose failed");
  const cv::Mat saved=r.clone();
  cv::Matx33d invalid=camera; invalid(0,0)=std::numeric_limits<double>::quiet_NaN();
  require(!solver.optimizeYawInOdom(armor,invalid,r,t) && cv::norm(r-saved)==0,
    "Invalid TF changed the IPPE pose");
  require(!solver.optimizeYawInOdom(armor,2*camera,r,t),"Non-rotation TF accepted");
  armor.left_light.top.x+=50;
  require(!solver.optimizeYawInOdom(armor,camera,r,t) && cv::norm(r-saved)==0,
    "Inconsistent corners changed the IPPE pose");

  std::cout << "PnP yaw optimizer: " << checks << " checks, " << cases
    << " tilted poses, " << accepted << " mirror corrections; max yaw error "
    << max_error << " deg, mean optimizer " << total_us/cases << " us\n";
  std::cout << "Noisy IPPE fixture: " << raw_noisy_yaw << " -> " << corrected_yaw
    << " deg (truth +30deg, 6m, pitch +20deg / roll +10deg)\n";
  return 0;
}
