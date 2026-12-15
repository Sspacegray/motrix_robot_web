// Live Streaming Robust-SLAM C++17 LIO Bag Runner for motrix_robot_web
// Reads any ROS 2 SQLite3 (.db3) LiDAR + IMU bag without ROS 2 runtime dependencies:
//   - Auto-detects PointCloud2 LiDAR topic + frame-matched IMU topic
//   - Runs full 15D ESKF LIO + Deskew + Ground-Normal Align + Loop Closure + SE(3) PGO
//   - Supports dynamic playback speed, pause/resume, and graceful stop via control.json
//   - Streams atomic live 3D point cloud snapshots (live_cloud.bin) + telemetry (live_status.json)
//   - Exports final PGO-optimized 3D HD map (hd_map.pcd) + 2D PGM/YAML + RoadNetwork
//
// Usage:
//   robust_lio_bag_runner <bag.db3> <out_dir>
//     [--speed 2.0] [--voxel 0.08] [--loop 1] [--duration 0]
//     [--lidar-topic auto] [--imu-topic auto] [--control-file <out_dir>/control.json]
//
// Live stream mode (MotrixSim 1.0 simulated mapping, identical LIO/PGO/live-map pipeline):
//   <sim_worker> | robust_lio_bag_runner - <out_dir> --config <profile.yaml>
//   stdin protocol (little-endian): "RSS1" magic, then records [u8 type][payload]:
//     1 = IMU   : f64 t, gx, gy, gz, ax, ay, az            (sensor frame, rad/s + m/s^2 or g)
//     2 = SCAN  : f64 t, f32 gt[4] (x,y,z,yaw rel. start; NaN = none), u32 n, n * f32[5] (x,y,z,i,offset_t)
//     3 = META  : f64 duration_hint_s
//     4 = WHEEL : f64 t, vx, vy, wz                       (base_link body-frame wheel odometry)
//     9 = END

#include <sqlite3.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "robust_nav/road_network.hpp"
#include "robust_slam/hd_map_builder.hpp"
#include "robust_slam/pcd_io.hpp"
#include "robust_slam/slam_pipeline.hpp"

using namespace robust_slam;
using namespace robust_nav;

namespace {

inline size_t cdrAlign(size_t off, size_t a) {
  return 4 + (((off - 4) + a - 1) & ~(a - 1));
}

inline bool readU32(const uint8_t* buf, size_t len, size_t& off, uint32_t& out) {
  off = cdrAlign(off, 4);
  if (off + 4 > len) return false;
  std::memcpy(&out, buf + off, 4);
  off += 4;
  return true;
}

inline bool readI32(const uint8_t* buf, size_t len, size_t& off, int32_t& out) {
  off = cdrAlign(off, 4);
  if (off + 4 > len) return false;
  std::memcpy(&out, buf + off, 4);
  off += 4;
  return true;
}

inline bool readStr(const uint8_t* buf, size_t len, size_t& off, std::string& out) {
  uint32_t n = 0;
  if (!readU32(buf, len, off, n) || off + n > len) return false;
  out.assign(reinterpret_cast<const char*>(buf + off), n > 0 ? n - 1 : 0);
  off += n;
  return true;
}

bool decodeCdrHeaderFrameId(const uint8_t* buf, size_t len, std::string& frame_id) {
  if (len < 20) return false;
  size_t off = 4;
  int32_t sec = 0;
  uint32_t nsec = 0;
  return readI32(buf, len, off, sec) && readU32(buf, len, off, nsec) && readStr(buf, len, off, frame_id);
}

bool decodeCdrImu(const uint8_t* buf, size_t len, ImuData& out) {
  if (len < 64) return false;
  size_t off = 4;
  int32_t sec = 0;
  uint32_t nsec = 0;
  std::string fid;
  if (!readI32(buf, len, off, sec) || !readU32(buf, len, off, nsec) || !readStr(buf, len, off, fid)) {
    return false;
  }
  off = cdrAlign(off, 8);
  if (off + 104 + 24 + 72 + 24 > len) return false;
  off += 104;
  double gx = 0.0, gy = 0.0, gz = 0.0, ax = 0.0, ay = 0.0, az = 0.0;
  std::memcpy(&gx, buf + off, 8);
  std::memcpy(&gy, buf + off + 8, 8);
  std::memcpy(&gz, buf + off + 16, 8);
  off += 24 + 72;
  std::memcpy(&ax, buf + off, 8);
  std::memcpy(&ay, buf + off + 8, 8);
  std::memcpy(&az, buf + off + 16, 8);
  out.timestamp = static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
  out.gyro = {gx, gy, gz};
  out.acc = {ax, ay, az};
  return true;
}

bool decodeCdrPointCloud2(const uint8_t* buf,
                          size_t len,
                          double min_r2,
                          double max_r2,
                          PointCloud& out) {
  if (len < 48) return false;
  size_t off = 4;
  int32_t sec = 0;
  uint32_t nsec = 0;
  std::string fid;
  if (!readI32(buf, len, off, sec) || !readU32(buf, len, off, nsec) || !readStr(buf, len, off, fid)) {
    return false;
  }
  uint32_t height = 0, width = 0, nfields = 0;
  if (!readU32(buf, len, off, height) || !readU32(buf, len, off, width) || !readU32(buf, len, off, nfields)) {
    return false;
  }
  int ox = -1, oy = -1, oz = -1, oi = -1, ot = -1;
  uint8_t dt_t = 0;
  for (uint32_t i = 0; i < nfields; ++i) {
    std::string fn;
    uint32_t foff = 0, fcnt = 0;
    if (!readStr(buf, len, off, fn) || !readU32(buf, len, off, foff)) return false;
    if (off + 1 > len) return false;
    const uint8_t fdt = buf[off++];
    if (!readU32(buf, len, off, fcnt)) return false;
    if (fn == "x") ox = static_cast<int>(foff);
    else if (fn == "y") oy = static_cast<int>(foff);
    else if (fn == "z") oz = static_cast<int>(foff);
    else if (fn == "intensity") oi = static_cast<int>(foff);
    else if (fn == "timestamp" || fn == "offset_time" || fn == "time" || fn == "t") {
      ot = static_cast<int>(foff);
      dt_t = fdt;
    }
  }
  if (ox < 0 || oy < 0 || oz < 0 || off + 1 > len) return false;
  ++off;  // is_bigendian
  uint32_t pstep = 0, rstep = 0, dlen = 0;
  if (!readU32(buf, len, off, pstep) || !readU32(buf, len, off, rstep) || !readU32(buf, len, off, dlen)) {
    return false;
  }
  if (pstep == 0 || off + dlen > len) return false;

  const size_t npts = std::min<size_t>(static_cast<size_t>(height) * width, dlen / pstep);
  out.timestamp = static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
  out.frame_id = fid;
  out.points.clear();
  out.points.reserve(npts / 2);

  const uint8_t* base = buf + off;
  for (size_t i = 0; i < npts; ++i) {
    const uint8_t* row = base + i * pstep;
    Point3D pt;
    std::memcpy(&pt.x, row + ox, 4);
    std::memcpy(&pt.y, row + oy, 4);
    std::memcpy(&pt.z, row + oz, 4);
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
    const double r2 = static_cast<double>(pt.x) * pt.x +
                      static_cast<double>(pt.y) * pt.y +
                      static_cast<double>(pt.z) * pt.z;
    if (r2 < min_r2 || r2 > max_r2) continue;
    if (oi >= 0) std::memcpy(&pt.intensity, row + oi, 4);
    if (ot >= 0) {
      if (dt_t == 8) {
        double tv = 0.0;
        std::memcpy(&tv, row + ot, 8);
        pt.offset_time = static_cast<float>(tv > 1e6 ? (tv - out.timestamp) : tv);
      } else if (dt_t == 7) {
        std::memcpy(&pt.offset_time, row + ot, 4);
      }
    }
    out.points.push_back(pt);
  }
  return true;
}

bool decodeCdrOdometryTwist(const uint8_t* buf, size_t len, WheelOdomData& out) {
  // nav_msgs/msg/Odometry: header, child_frame_id, PoseWithCovariance(7+36 f64), TwistWithCovariance(6+36 f64)
  if (len < 64) return false;
  size_t off = 4;
  int32_t sec = 0;
  uint32_t nsec = 0;
  std::string fid, child;
  if (!readI32(buf, len, off, sec) || !readU32(buf, len, off, nsec) || !readStr(buf, len, off, fid) ||
      !readStr(buf, len, off, child)) {
    return false;
  }
  off = cdrAlign(off, 8);
  off += (7 + 36) * 8;
  if (off + 6 * 8 > len) return false;
  double tw[6];
  std::memcpy(tw, buf + off, sizeof(tw));
  out.timestamp = static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
  out.linear_vel = {tw[0], tw[1], tw[2]};
  out.angular_vel = {tw[3], tw[4], tw[5]};
  out.valid = std::isfinite(tw[0]) && std::isfinite(tw[1]) && std::isfinite(tw[5]);
  return true;
}

struct ControlState {
  double speed{2.0};
  bool paused{false};
  bool stop{false};
};

// Lightweight JSON key extractor for tiny control.json written by Python backend
void readControlFile(const std::string& path, ControlState& ctrl) {
  if (path.empty()) return;
  std::ifstream f(path);
  if (!f.good()) return;
  std::stringstream ss;
  ss << f.rdbuf();
  const std::string s = ss.str();

  auto pos_speed = s.find("\"speed\"");
  if (pos_speed != std::string::npos) {
    auto colon = s.find(':', pos_speed);
    if (colon != std::string::npos) {
      try {
        double v = std::stod(s.substr(colon + 1));
        if (std::isfinite(v)) ctrl.speed = std::max(0.25, std::min(16.0, v));
      } catch (...) {}
    }
  }
  auto pos_paused = s.find("\"paused\"");
  if (pos_paused != std::string::npos) {
    auto colon = s.find(':', pos_paused);
    if (colon != std::string::npos) {
      auto sub = s.substr(colon + 1, 12);
      ctrl.paused = (sub.find("true") != std::string::npos);
    }
  }
  auto pos_stop = s.find("\"stop\"");
  if (pos_stop != std::string::npos) {
    auto colon = s.find(':', pos_stop);
    if (colon != std::string::npos) {
      auto sub = s.substr(colon + 1, 12);
      ctrl.stop = (sub.find("true") != std::string::npos);
    }
  }
}

struct LiveVoxelPt {
  float x, y, z, label;
};

struct LiveVoxelAccum {
  float sx, sy, sz;
  float min_r;
  uint16_t cnt;
  uint8_t label;
};

struct TrajPt {
  float x, y, z, yaw;
};

inline int64_t packVoxelKey(int32_t ix, int32_t iy, int32_t iz) {
  const uint64_t ux = static_cast<uint64_t>(ix + 1048576) & 0x1FFFFFULL;
  const uint64_t uy = static_cast<uint64_t>(iy + 1048576) & 0x1FFFFFULL;
  const uint64_t uz = static_cast<uint64_t>(iz + 524288) & 0xFFFFFULL;
  return static_cast<int64_t>((ux << 41) | (uy << 20) | uz);
}

// Append-only HdMapBuilder-style best-range voxel map for razor-sharp, zero-flicker 3D incremental streaming!
struct BestRangeLiveMap {
  static constexpr size_t kMaxLivePts = 450000;
  double voxel_m{0.07};
  double inv_v{1.0 / 0.07};
  double max_range_m{20.0};
  uint32_t revision{1};
  std::vector<LiveVoxelPt> pts;
  std::vector<LiveVoxelAccum> acc;
  std::unordered_map<int64_t, uint32_t> key2idx;

  void init(double v_m, double max_r_m) {
    voxel_m = std::max(0.04, v_m);
    inv_v = 1.0 / voxel_m;
    max_range_m = std::max(6.0, std::min(16.0, max_r_m));
    pts.clear();
    acc.clear();
    key2idx.clear();
    pts.reserve(120000);
    acc.reserve(120000);
    key2idx.reserve(120000);
  }

  void clearForRebuild() {
    pts.clear();
    acc.clear();
    key2idx.clear();
    ++revision;
  }

  // Never drop new rooms when a huge bag hits kMaxLivePts: uniformly coarsen voxels & keep 100% coverage!
  void recompactCoarser() {
    voxel_m = std::min(0.45, voxel_m * 1.35);
    inv_v = 1.0 / voxel_m;
    std::vector<LiveVoxelPt> old_pts = std::move(pts);
    std::vector<LiveVoxelAccum> old_acc = std::move(acc);
    pts.clear();
    acc.clear();
    key2idx.clear();
    pts.reserve(old_pts.size());
    acc.reserve(old_acc.size());
    key2idx.reserve(old_pts.size());
    const double inv_ceil = 1.0 / std::max(0.22, voxel_m * 2.2);

    for (size_t i = 0; i < old_pts.size(); ++i) {
      const auto& p = old_pts[i];
      const auto& a = old_acc[i];
      const double iv = (a.label == 2) ? inv_ceil : inv_v;
      const int32_t ix = static_cast<int32_t>(std::floor(p.x * iv));
      const int32_t iy = static_cast<int32_t>(std::floor(p.y * iv));
      const int32_t iz = static_cast<int32_t>(std::floor(p.z * iv));
      const int64_t key = packVoxelKey(ix, iy, iz);
      auto it = key2idx.find(key);
      if (it == key2idx.end()) {
        key2idx.emplace(key, static_cast<uint32_t>(pts.size()));
        pts.push_back(p);
        acc.push_back(a);
      } else if (a.min_r < acc[it->second].min_r) {
        pts[it->second] = p;
        acc[it->second] = a;
      }
    }
    ++revision;
  }

  void insertBodyCloud(const SE3d& pose, const PointCloud& cloud, uint8_t label) {
    // Keep ground hits tightly within reliable near-field (<=8 m) to prevent grazing floor-ring halos
    const double eff_r = (label == 0) ? std::min(max_range_m, 8.0) : max_range_m;
    const double max_r2 = eff_r * eff_r;
    const float flabel = static_cast<float>(label);
    // Keep crisp fine voxels for ground & walls, use coarser voxels for ceiling so 90%+ budget goes to structure
    const double iv = (label == 2) ? (1.0 / std::max(0.22, voxel_m * 2.2)) : inv_v;
    for (const auto& pt : cloud.points) {
      const double r2 = static_cast<double>(pt.x) * pt.x +
                        static_cast<double>(pt.y) * pt.y +
                        static_cast<double>(pt.z) * pt.z;
      if (r2 < 0.25 || r2 > max_r2) continue;
      const float r = static_cast<float>(std::sqrt(r2));
      const Vec3d w = pose.transformPoint({pt.x, pt.y, pt.z});
      // Reject grazing floor points misclassified into obstacle cloud (removes scattered floor speckle)
      if (label == 1 && w.z < 0.16 && r > 2.0f) continue;
      const int32_t ix = static_cast<int32_t>(std::floor(w.x * iv));
      const int32_t iy = static_cast<int32_t>(std::floor(w.y * iv));
      const int32_t iz = static_cast<int32_t>(std::floor(w.z * iv));
      const int64_t key = packVoxelKey(ix, iy, iz);
      auto it = key2idx.find(key);
      if (it == key2idx.end()) {
        if (pts.size() >= kMaxLivePts) {
          recompactCoarser();
          return;
        }
        const uint32_t idx = static_cast<uint32_t>(pts.size());
        key2idx.emplace(key, idx);
        pts.push_back({static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z), flabel});
        acc.push_back({static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z), r, 1, label});
      } else {
        auto& a = acc[it->second];
        auto& p = pts[it->second];
        // Best-range fusion: close crisp scans always win over grazing far-range halo points!
        if (r < a.min_r * 0.82f) {
          a.sx = static_cast<float>(w.x);
          a.sy = static_cast<float>(w.y);
          a.sz = static_cast<float>(w.z);
          a.min_r = r;
          a.cnt = 1;
          a.label = label;
          p = {a.sx, a.sy, a.sz, flabel};
        } else if (r <= a.min_r * 1.35f && a.cnt < 24) {
          a.sx += static_cast<float>(w.x);
          a.sy += static_cast<float>(w.y);
          a.sz += static_cast<float>(w.z);
          ++a.cnt;
          if (r < a.min_r) a.min_r = r;
          const float inv_c = 1.0f / static_cast<float>(a.cnt);
          p.x = a.sx * inv_c;
          p.y = a.sy * inv_c;
          p.z = a.sz * inv_c;
          // Prefer obstacle label over ceiling/ground on shared border voxels
          if (label == 1) p.label = 1.0f;
        }
      }
    }
  }
};

std::string jsonEscape(const std::string& s) {
  std::string out;
  out.reserve(s.size() + 4);
  for (char c : s) {
    if (c == '\\') out += "\\\\";
    else if (c == '"') out += "\\\"";
    else if (c == '\n') out += "\\n";
    else out += c;
  }
  return out;
}

void writeAtomicText(const std::string& path, const std::string& content) {
  const std::string tmp = path + ".tmp";
  {
    std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
    f.write(content.data(), static_cast<std::streamsize>(content.size()));
  }
  std::error_code ec;
  std::filesystem::rename(tmp, path, ec);
}

// Binary v2 format ('SLM2'): [magic:u32][revision:u32][n_pts:u32][n_traj:u32][pts:4f*n_pts][traj:4f*n_traj]
void writeLiveCloudBin(const std::string& path,
                       const BestRangeLiveMap& map,
                       const std::vector<TrajPt>& traj) {
  const std::string tmp = path + ".tmp";
  const uint32_t magic = 0x324D4C53u;  // "SLM2"
  const uint32_t rev = map.revision;
  const uint32_t n_pts = static_cast<uint32_t>(map.pts.size());
  const uint32_t n_traj = static_cast<uint32_t>(traj.size());
  {
    std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
    f.write(reinterpret_cast<const char*>(&magic), 4);
    f.write(reinterpret_cast<const char*>(&rev), 4);
    f.write(reinterpret_cast<const char*>(&n_pts), 4);
    f.write(reinterpret_cast<const char*>(&n_traj), 4);
    if (n_pts > 0) {
      f.write(reinterpret_cast<const char*>(map.pts.data()),
              static_cast<std::streamsize>(n_pts * sizeof(LiveVoxelPt)));
    }
    if (n_traj > 0) {
      f.write(reinterpret_cast<const char*>(traj.data()),
              static_cast<std::streamsize>(n_traj * sizeof(TrajPt)));
    }
  }
  std::error_code ec;
  std::filesystem::rename(tmp, path, ec);
}

void rebuildLiveVoxelsFromKeyframes(const std::vector<Keyframe>& kfs,
                                    const std::vector<PointCloud>& kf_ceils,
                                    BestRangeLiveMap& out_map,
                                    std::vector<TrajPt>& out_traj) {
  out_map.clearForRebuild();
  out_traj.clear();
  out_traj.reserve(kfs.size());

  for (size_t i = 0; i < kfs.size(); ++i) {
    const auto& kf = kfs[i];
    const Vec3d rpy = kf.opt_pose.rpy();
    out_traj.push_back({
        static_cast<float>(kf.opt_pose.t.x),
        static_cast<float>(kf.opt_pose.t.y),
        static_cast<float>(kf.opt_pose.t.z),
        static_cast<float>(rpy.z),
    });
    out_map.insertBodyCloud(kf.opt_pose, kf.body_ground_cloud, 0);
    out_map.insertBodyCloud(kf.opt_pose, kf.body_obstacle_cloud, 1);
    if (i < kf_ceils.size()) {
      out_map.insertBodyCloud(kf.opt_pose, kf_ceils[i], 2);
    }
  }
}

bool parseCsv6(const std::string& s, double out[6]) {
  std::stringstream ss(s);
  std::string item;
  int idx = 0;
  while (std::getline(ss, item, ',') && idx < 6) {
    try {
      out[idx++] = std::stod(item);
    } catch (...) {
      return false;
    }
  }
  return idx == 6;
}

struct TopicInfo {
  int id{-1};
  std::string name;
  std::string type;
  int64_t count{0};
  std::string frame_id;
};

// Lightweight zero-dependency flat ROS2 ros__parameters YAML key-value reader
std::unordered_map<std::string, std::string> parseSimpleYamlParams(const std::string& path) {
  std::unordered_map<std::string, std::string> out;
  std::ifstream f(path);
  if (!f.good()) return out;
  std::string line;
  while (std::getline(f, line)) {
    // Strip comments (respecting quotes lightly)
    bool in_q = false;
    for (size_t i = 0; i < line.size(); ++i) {
      if (line[i] == '"' || line[i] == '\'') in_q = !in_q;
      else if (line[i] == '#' && !in_q) {
        line.resize(i);
        break;
      }
    }
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    auto trim = [](std::string s) {
      size_t a = s.find_first_not_of(" \t\r\n");
      if (a == std::string::npos) return std::string{};
      size_t b = s.find_last_not_of(" \t\r\n");
      return s.substr(a, b - a + 1);
    };
    std::string k = trim(line.substr(0, colon));
    std::string v = trim(line.substr(colon + 1));
    if (k.empty() || v.empty()) continue;
    if (v.size() >= 2 && ((v.front() == '"' && v.back() == '"') || (v.front() == '\'' && v.back() == '\''))) {
      v = v.substr(1, v.size() - 2);
    }
    out[k] = v;
  }
  return out;
}

bool yamlGetDouble(const std::unordered_map<std::string, std::string>& m, const std::string& k, double& out) {
  auto it = m.find(k);
  if (it == m.end()) return false;
  try {
    out = std::stod(it->second);
    return std::isfinite(out);
  } catch (...) {
    return false;
  }
}

bool yamlGetBool(const std::unordered_map<std::string, std::string>& m, const std::string& k, bool& out) {
  auto it = m.find(k);
  if (it == m.end()) return false;
  std::string s = it->second;
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (s == "true" || s == "1" || s == "yes") {
    out = true;
    return true;
  }
  if (s == "false" || s == "0" || s == "no") {
    out = false;
    return true;
  }
  return false;
}

inline bool readStdinExact(void* dst, size_t n) {
  return n == 0 || std::fread(dst, 1, n, stdin) == n;
}

inline int64_t timeKeyUs(double t) {
  return static_cast<int64_t>(std::llround(t * 1e6));
}

struct GtSample {
  float x, y, z, yaw;
};

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "Usage: robust_lio_bag_runner <bag.db3|-> <out_dir> "
              << "[--config profile.yaml] [--speed 2.0] [--voxel 0.08] [--loop 1] [--duration 0] "
              << "[--lidar-topic auto] [--imu-topic auto] [--control-file path]\n";
    return 1;
  }

  const std::string db_path = argv[1];
  const std::string out_dir = argv[2];
  ControlState ctrl;
  ctrl.speed = 2.0;
  double voxel_res = 0.08;
  bool enable_loop = true;
  bool cli_loop_set = false;
  double duration_sec = 0.0;
  std::string config_path;
  std::string lidar_topic = "auto";
  std::string imu_topic = "auto";
  std::string control_file = out_dir + "/control.json";
  std::string cli_lidar_ext;
  std::string cli_imu_ext;
  std::string cli_imu_scale = "auto";
  double cli_max_range = -1.0;
  int cli_floor_z_prior = -1;

  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) config_path = argv[++i];
    else if (arg == "--speed" && i + 1 < argc) ctrl.speed = std::max(0.25, std::min(16.0, std::stod(argv[++i])));
    else if (arg == "--voxel" && i + 1 < argc) voxel_res = std::max(0.03, std::min(0.5, std::stod(argv[++i])));
    else if (arg == "--loop" && i + 1 < argc) {
      enable_loop = (std::stoi(argv[++i]) != 0);
      cli_loop_set = true;
    } else if (arg == "--duration" && i + 1 < argc) duration_sec = std::stod(argv[++i]);
    else if (arg == "--lidar-topic" && i + 1 < argc) lidar_topic = argv[++i];
    else if (arg == "--imu-topic" && i + 1 < argc) imu_topic = argv[++i];
    else if (arg == "--control-file" && i + 1 < argc) control_file = argv[++i];
    else if (arg == "--lidar-extrinsic" && i + 1 < argc) cli_lidar_ext = argv[++i];
    else if (arg == "--imu-extrinsic" && i + 1 < argc) cli_imu_ext = argv[++i];
    else if (arg == "--imu-acc-scale" && i + 1 < argc) cli_imu_scale = argv[++i];
    else if (arg == "--max-range" && i + 1 < argc) cli_max_range = std::stod(argv[++i]);
    else if (arg == "--floor-z-prior" && i + 1 < argc) cli_floor_z_prior = std::stoi(argv[++i]);
  }

  const auto yparams = config_path.empty() ? std::unordered_map<std::string, std::string>{}
                                           : parseSimpleYamlParams(config_path);
  const std::string config_profile_name =
      config_path.empty() ? "generic_default" : std::filesystem::path(config_path).filename().string();
  if (lidar_topic == "auto" && yparams.count("lidar_topic")) lidar_topic = yparams.at("lidar_topic");
  if (imu_topic == "auto" && yparams.count("imu_topic")) imu_topic = yparams.at("imu_topic");

  std::filesystem::create_directories(out_dir);
  const std::string cache_dir = out_dir + "/tile_cache";
  std::filesystem::create_directories(cache_dir);
  const std::string status_path = out_dir + "/live_status.json";
  const std::string cloud_path = out_dir + "/live_cloud.bin";
  const bool stream_mode = (db_path == "-" || db_path == "stdin");

  // Ground-truth trajectory accuracy (only available in simulated stream mode)
  std::map<int64_t, GtSample> gt_by_time;
  double gt_err_sum = 0.0, gt_err_sq = 0.0, gt_err_max = 0.0, gt_err_cur = 0.0;
  int64_t gt_err_n = 0;
  double gt_final_rmse = -1.0;
  double gt_final_max = -1.0;
  bool cfg_wheel_fusion = false;

  auto findGt = [&](double t, GtSample& out) -> bool {
    if (gt_by_time.empty()) return false;
    const int64_t k = timeKeyUs(t);
    auto it = gt_by_time.lower_bound(k);
    int64_t best_d = std::numeric_limits<int64_t>::max();
    const GtSample* best = nullptr;
    if (it != gt_by_time.end()) {
      best_d = std::llabs(it->first - k);
      best = &it->second;
    }
    if (it != gt_by_time.begin()) {
      auto pv = std::prev(it);
      const int64_t d = std::llabs(pv->first - k);
      if (d < best_d) {
        best_d = d;
        best = &pv->second;
      }
    }
    if (!best || best_d > 60000) return false;  // 60 ms tolerance
    out = *best;
    return true;
  };

  auto writeStatus = [&](const std::string& state,
                         int64_t frames_done,
                         int64_t frames_total,
                         double sim_t,
                         double sim_dur,
                         size_t pts_accum,
                         size_t keyframes,
                         size_t loops,
                         double median_ms,
                         double path_m,
                         const std::string& imu_unit,
                         const std::string& l_topic,
                         const std::string& i_topic,
                         const TrajPt& cur_pose,
                         const std::string& final_pcd,
                         const std::string& err) {
    const double pct = frames_total > 0
                           ? std::min(100.0, 100.0 * static_cast<double>(frames_done) / static_cast<double>(frames_total))
                           : 0.0;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4)
        << "{"
        << "\"state\":\"" << jsonEscape(state) << "\","
        << "\"engine\":\"robust_slam_lio\","
        << "\"frames_done\":" << frames_done << ","
        << "\"frames_total\":" << frames_total << ","
        << "\"progress_pct\":" << std::setprecision(1) << pct << ","
        << "\"sim_time_s\":" << std::setprecision(2) << sim_t << ","
        << "\"sim_duration_s\":" << std::setprecision(2) << sim_dur << ","
        << "\"speed\":" << std::setprecision(2) << ctrl.speed << ","
        << "\"points_accumulated\":" << pts_accum << ","
        << "\"keyframes\":" << keyframes << ","
        << "\"loops\":" << loops << ","
        << "\"median_ms\":" << std::setprecision(2) << median_ms << ","
        << "\"path_m\":" << std::setprecision(2) << path_m << ","
        << "\"imu_unit\":\"" << jsonEscape(imu_unit) << "\","
        << "\"config_profile\":\"" << jsonEscape(config_profile_name) << "\","
        << "\"lidar_topic\":\"" << jsonEscape(l_topic) << "\","
        << "\"imu_topic\":\"" << jsonEscape(i_topic) << "\","
        << "\"current_pose\":{\"x\":" << std::setprecision(4) << cur_pose.x
        << ",\"y\":" << cur_pose.y << ",\"z\":" << cur_pose.z << ",\"yaw\":" << cur_pose.yaw << "},"
        << "\"final_pcd_path\":\"" << jsonEscape(final_pcd) << "\","
        << "\"source_kind\":\"" << (stream_mode ? "stream" : "db3") << "\","
        << "\"wheel_fusion\":" << (cfg_wheel_fusion ? "true" : "false") << ","
        << "\"gt_samples\":" << gt_err_n << ","
        << "\"gt_ate_mean_m\":" << std::setprecision(4) << (gt_err_n > 0 ? gt_err_sum / gt_err_n : -1.0) << ","
        << "\"gt_ate_rmse_m\":" << (gt_err_n > 0 ? std::sqrt(gt_err_sq / gt_err_n) : -1.0) << ","
        << "\"gt_ate_max_m\":" << (gt_err_n > 0 ? gt_err_max : -1.0) << ","
        << "\"gt_err_cur_m\":" << (gt_err_n > 0 ? gt_err_cur : -1.0) << ","
        << "\"gt_final_rmse_m\":" << gt_final_rmse << ","
        << "\"gt_final_max_m\":" << gt_final_max << ","
        << "\"error\":\"" << jsonEscape(err) << "\""
        << "}\n";
    writeAtomicText(status_path, oss.str());
  };

  TrajPt cur_pose{0.0f, 0.0f, 0.0f, 0.0f};
  writeStatus("loading", 0, 0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, "auto", lidar_topic, imu_topic, cur_pose, "", "");

  sqlite3* db = nullptr;
  if (!stream_mode && sqlite3_open_v2(db_path.c_str(), &db, SQLITE_OPEN_READONLY, nullptr) != SQLITE_OK) {
    writeStatus("error", 0, 0, 0, 0, 0, 0, 0, 0, 0, "auto", lidar_topic, imu_topic, cur_pose, "",
                "Failed to open SQLite bag: " + db_path);
    return 2;
  }

  std::vector<TopicInfo> topics;
  sqlite3_stmt* st = nullptr;
  TopicInfo sel_lidar;
  TopicInfo sel_imu;
  double sim_dur_s = 0.0;
  int64_t t_end_ns = std::numeric_limits<int64_t>::max();
  int64_t total_scans = 0;

  if (!stream_mode) {
  // Discover all topics + message counts + sample frame_id
  sqlite3_prepare_v2(db, "SELECT id, name, type FROM topics", -1, &st, nullptr);
  while (sqlite3_step(st) == SQLITE_ROW) {
    TopicInfo ti;
    ti.id = sqlite3_column_int(st, 0);
    ti.name = reinterpret_cast<const char*>(sqlite3_column_text(st, 1));
    ti.type = reinterpret_cast<const char*>(sqlite3_column_text(st, 2));
    topics.push_back(std::move(ti));
  }
  sqlite3_finalize(st);

  for (auto& ti : topics) {
    sqlite3_prepare_v2(db, "SELECT COUNT(*) FROM messages WHERE topic_id=?", -1, &st, nullptr);
    sqlite3_bind_int(st, 1, ti.id);
    if (sqlite3_step(st) == SQLITE_ROW) ti.count = sqlite3_column_int64(st, 0);
    sqlite3_finalize(st);
    if (ti.count > 0 && (ti.type.find("PointCloud2") != std::string::npos || ti.type.find("Imu") != std::string::npos)) {
      sqlite3_prepare_v2(db, "SELECT data FROM messages WHERE topic_id=? LIMIT 1", -1, &st, nullptr);
      sqlite3_bind_int(st, 1, ti.id);
      if (sqlite3_step(st) == SQLITE_ROW) {
        const uint8_t* b = static_cast<const uint8_t*>(sqlite3_column_blob(st, 0));
        const size_t n = static_cast<size_t>(sqlite3_column_bytes(st, 0));
        if (b && n > 20) decodeCdrHeaderFrameId(b, n, ti.frame_id);
      }
      sqlite3_finalize(st);
    }
  }

  // Pick LiDAR topic
  for (const auto& ti : topics) {
    if (ti.count <= 0) continue;
    if (lidar_topic != "auto" && !lidar_topic.empty()) {
      if (ti.name == lidar_topic) {
        sel_lidar = ti;
        break;
      }
    } else if (ti.type.find("PointCloud2") != std::string::npos) {
      if (sel_lidar.id < 0 || ti.name.find("lidar") != std::string::npos) {
        sel_lidar = ti;
      }
    }
  }

  // Pick IMU topic (strongly prefer exact frame_id match with LiDAR, e.g. livox_frame!)
  for (const auto& ti : topics) {
    if (ti.count <= 0) continue;
    if (imu_topic != "auto" && !imu_topic.empty()) {
      if (ti.name == imu_topic) {
        sel_imu = ti;
        break;
      }
    } else if (ti.type.find("Imu") != std::string::npos) {
      if (!sel_lidar.frame_id.empty() && ti.frame_id == sel_lidar.frame_id) {
        sel_imu = ti;
        break;
      }
      if (sel_imu.id < 0 || ti.name.find("livox") != std::string::npos) {
        sel_imu = ti;
      }
    }
  }

  if (sel_lidar.id < 0 || sel_imu.id < 0) {
    sqlite3_close(db);
    writeStatus("error", 0, 0, 0, 0, 0, 0, 0, 0, 0, "auto", sel_lidar.name, sel_imu.name, cur_pose, "",
                "Bag missing required PointCloud2 LiDAR or Imu topic for 3D LIO");
    return 3;
  }

  int64_t t0_ns = 0, t_max_ns = 0;
  sqlite3_prepare_v2(db, "SELECT MIN(timestamp), MAX(timestamp) FROM messages WHERE topic_id IN (?, ?)", -1, &st, nullptr);
  sqlite3_bind_int(st, 1, sel_lidar.id);
  sqlite3_bind_int(st, 2, sel_imu.id);
  if (sqlite3_step(st) == SQLITE_ROW) {
    t0_ns = sqlite3_column_int64(st, 0);
    t_max_ns = sqlite3_column_int64(st, 1);
  }
  sqlite3_finalize(st);

  const double full_dur_s = std::max(0.1, static_cast<double>(t_max_ns - t0_ns) * 1e-9);
  sim_dur_s = (duration_sec > 0.1) ? std::min(full_dur_s, duration_sec) : full_dur_s;
  t_end_ns = (duration_sec > 0.1)
                 ? (t0_ns + static_cast<int64_t>(duration_sec * 1e9))
                 : std::numeric_limits<int64_t>::max();
  total_scans = sel_lidar.count;
  if (duration_sec > 0.1) {
    sqlite3_prepare_v2(db, "SELECT COUNT(*) FROM messages WHERE topic_id=? AND timestamp<=?", -1, &st, nullptr);
    sqlite3_bind_int(st, 1, sel_lidar.id);
    sqlite3_bind_int64(st, 2, t_end_ns);
    if (sqlite3_step(st) == SQLITE_ROW) total_scans = sqlite3_column_int64(st, 0);
    sqlite3_finalize(st);
  }
  } else {
    // Live MotrixSim stream: topics are virtual labels (same names the sim worker records into .db3)
    sel_lidar.name = (lidar_topic != "auto" && !lidar_topic.empty()) ? lidar_topic : "/sim/lidar_points";
    sel_imu.name = (imu_topic != "auto" && !imu_topic.empty()) ? imu_topic : "/sim/imu";
    sel_lidar.frame_id = "sim_mid360";
    sel_imu.frame_id = "sim_mid360";
    if (duration_sec > 0.1) {
      sim_dur_s = duration_sec;
      total_scans = static_cast<int64_t>(duration_sec * 10.0);
    }
  }

  // Configure Robust-SLAM LIO Pipeline strictly from external YAML profile + CLI parameters
  SlamPipelineConfig cfg;
  cfg.mode = SlamMode::MAPPING_ONLY;
  cfg.use_2d_scan = false;
  cfg.integrate_before_lio_init = false;

  double lx = 0.0, ly = 0.0, lz = 0.0, lr = 0.0, lp = 0.0, lyaw = 0.0;
  yamlGetDouble(yparams, "lidar2base_x", lx);
  yamlGetDouble(yparams, "lidar2base_y", ly);
  yamlGetDouble(yparams, "lidar2base_z", lz);
  yamlGetDouble(yparams, "lidar2base_roll", lr);
  yamlGetDouble(yparams, "lidar2base_pitch", lp);
  yamlGetDouble(yparams, "lidar2base_yaw", lyaw);
  if (!cli_lidar_ext.empty()) {
    double v[6];
    if (parseCsv6(cli_lidar_ext, v)) {
      constexpr double kD2R = 3.14159265358979323846 / 180.0;
      lx = v[0]; ly = v[1]; lz = v[2];
      lr = v[3] * kD2R; lp = v[4] * kD2R; lyaw = v[5] * kD2R;
    }
  }
  cfg.lio.T_body_lidar = SE3d::fromXYZRPY(lx, ly, lz, lr, lp, lyaw);

  double ix = 0.0, iy = 0.0, iz = 0.0, ir = 0.0, ip = 0.0, iyaw = 0.0;
  yamlGetDouble(yparams, "imu2base_x", ix);
  yamlGetDouble(yparams, "imu2base_y", iy);
  yamlGetDouble(yparams, "imu2base_z", iz);
  yamlGetDouble(yparams, "imu2base_roll", ir);
  yamlGetDouble(yparams, "imu2base_pitch", ip);
  yamlGetDouble(yparams, "imu2base_yaw", iyaw);
  if (!cli_imu_ext.empty()) {
    double v[6];
    if (parseCsv6(cli_imu_ext, v)) {
      constexpr double kD2R = 3.14159265358979323846 / 180.0;
      ix = v[0]; iy = v[1]; iz = v[2];
      ir = v[3] * kD2R; ip = v[4] * kD2R; iyaw = v[5] * kD2R;
    }
  }
  cfg.lio.T_body_imu = SE3d::fromXYZRPY(ix, iy, iz, ir, ip, iyaw);

  cfg.lio.auto_detect_imu_acc_unit = true;
  bool btmp = false;
  if (yamlGetBool(yparams, "imu_acc_in_g", btmp)) cfg.lio.imu_acc_in_g = btmp;
  if (cli_imu_scale == "g" || cli_imu_scale == "9.81") {
    cfg.lio.auto_detect_imu_acc_unit = false;
    cfg.lio.imu_acc_in_g = true;
  } else if (cli_imu_scale == "mps2" || cli_imu_scale == "1.0" || cli_imu_scale == "1") {
    cfg.lio.auto_detect_imu_acc_unit = false;
    cfg.lio.imu_acc_in_g = false;
  }
  cfg.lio.enable_wheel_fusion = false;
  if (yamlGetBool(yparams, "enable_wheel_fusion", btmp)) cfg.lio.enable_wheel_fusion = btmp;
  if (yamlGetBool(yparams, "enable_adaptive_wheel_cov", btmp)) cfg.lio.enable_adaptive_wheel_cov = btmp;
  cfg.lio.enable_deskew = true;
  if (yamlGetBool(yparams, "enable_deskew", btmp)) cfg.lio.enable_deskew = btmp;
  cfg.lio.enable_post_ieskf_redeskew = true;
  cfg.lio.enable_ground_normal_init_align = true;
  cfg.lio.ground_align_max_deg = 12.0;

  cfg.lio.min_range_m = 0.55;
  cfg.lio.max_range_m = 45.0;
  double dtmp = 0.0;
  if (yamlGetDouble(yparams, "min_range", dtmp)) cfg.lio.min_range_m = dtmp;
  if (yamlGetDouble(yparams, "max_range", dtmp)) cfg.lio.max_range_m = dtmp;
  if (cli_max_range > 2.0) cfg.lio.max_range_m = cli_max_range;
  cfg.map_max_range_m = cfg.lio.max_range_m;

  cfg.lio.enable_self_filter = true;
  if (yamlGetBool(yparams, "enable_self_filter", btmp)) cfg.lio.enable_self_filter = btmp;
  Vec3d smin = cfg.ground.self_box_min;  // core default [-0.50, -0.55, -0.10]
  Vec3d smax = cfg.ground.self_box_max;  // core default [ 0.50,  0.55,  1.80]
  yamlGetDouble(yparams, "self_box_min_x", smin.x);
  yamlGetDouble(yparams, "self_box_min_y", smin.y);
  yamlGetDouble(yparams, "self_box_min_z", smin.z);
  yamlGetDouble(yparams, "self_box_max_x", smax.x);
  yamlGetDouble(yparams, "self_box_max_y", smax.y);
  yamlGetDouble(yparams, "self_box_max_z", smax.z);
  cfg.lio.self_box_min = smin;
  cfg.lio.self_box_max = smax;
  cfg.ground.self_box_min = smin;
  cfg.ground.self_box_max = smax;
  if (yamlGetDouble(yparams, "sensor_height", dtmp)) cfg.ground.sensor_height = dtmp;
  if (yamlGetDouble(yparams, "max_traversable_slope_deg", dtmp)) cfg.ground.max_traversable_slope_deg = dtmp;
  if (yamlGetBool(yparams, "mode_3d_traversability", btmp)) cfg.ground.mode_3d_traversability = btmp;

  cfg.lio.scan_downsample_leaf_m = 0.18;
  cfg.lio.local_map_voxel_m = 0.25;
  cfg.lio.local_map_min_pt_dist_m = 0.05;
  cfg.lio.local_map_max_pts_per_voxel = 14;
  cfg.lio.local_map_keep_radius_m = 50.0;
  cfg.lio.local_map_insert_max_range_m = std::min(40.0, cfg.lio.max_range_m);
  cfg.lio.max_plane_rmse_m = 0.07;
  cfg.lio.max_plane_eigen_ratio = 0.09;
  cfg.lio.huber_delta_m = 0.08;

  if (!cli_loop_set && yamlGetBool(yparams, "enable_loop_closure", btmp)) enable_loop = btmp;
  cfg.enable_backend_pgo = enable_loop;
  cfg.backend.enable_loop_closure = enable_loop;
  if (yamlGetDouble(yparams, "loop_search_radius_m", dtmp)) cfg.backend.loop_search_radius_m = dtmp;
  if (yamlGetDouble(yparams, "sc_top_k_candidates", dtmp)) cfg.backend.sc_top_k_candidates = std::max(0, static_cast<int>(std::llround(dtmp)));
  if (yamlGetDouble(yparams, "sc_dist_thresh", dtmp)) cfg.backend.sc_dist_thresh = dtmp;
  if (yamlGetDouble(yparams, "min_loop_travel_m", dtmp)) cfg.backend.min_loop_travel_m = dtmp;
  if (yamlGetDouble(yparams, "min_travel_between_accepted_loops_m", dtmp)) cfg.backend.min_travel_between_accepted_loops_m = dtmp;
  if (yamlGetDouble(yparams, "loop_tight_fitness_thresh", dtmp)) cfg.backend.loop_tight_fitness_thresh = dtmp;
  if (yamlGetDouble(yparams, "loop_fitness_thresh", dtmp)) cfg.backend.loop_fitness_thresh = dtmp;
  if (yamlGetDouble(yparams, "loop_raw_fitness_thresh", dtmp)) cfg.backend.loop_raw_fitness_thresh = dtmp;
  if (yamlGetDouble(yparams, "loop_max_rmse_m", dtmp)) cfg.backend.loop_max_rmse_m = dtmp;
  if (yamlGetDouble(yparams, "loop_max_icp_shift_from_guess_m", dtmp)) cfg.backend.loop_max_icp_shift_from_guess_m = dtmp;
  if (yamlGetDouble(yparams, "loop_max_icp_yaw_from_guess_deg", dtmp)) cfg.backend.loop_max_icp_yaw_from_guess_deg = dtmp;
  if (yamlGetDouble(yparams, "loop_max_correction_frac_of_path", dtmp)) cfg.backend.loop_max_correction_frac_of_path = dtmp;
  if (yamlGetDouble(yparams, "loop_max_abs_xy_correction_m", dtmp)) cfg.backend.loop_max_abs_xy_correction_m = dtmp;
  if (yamlGetDouble(yparams, "loop_max_z_correction_m", dtmp)) cfg.backend.loop_max_z_correction_m = dtmp;
  if (yamlGetDouble(yparams, "loop_reciprocal_trans_tol_m", dtmp)) cfg.backend.loop_reciprocal_trans_tol_m = dtmp;
  if (yamlGetDouble(yparams, "loop_reciprocal_yaw_tol_deg", dtmp)) cfg.backend.loop_reciprocal_yaw_tol_deg = dtmp;
  if (yamlGetDouble(yparams, "pgo_max_loop_edge_residual_m", dtmp)) cfg.backend.pgo_max_loop_edge_residual_m = dtmp;
  if (yamlGetDouble(yparams, "pgo_max_odom_residual_rms_m", dtmp)) cfg.backend.pgo_max_odom_residual_rms_m = dtmp;
  if (yamlGetBool(yparams, "enable_floor_z_prior", btmp)) cfg.backend.enable_floor_z_prior = btmp;
  if (cli_floor_z_prior >= 0) cfg.backend.enable_floor_z_prior = (cli_floor_z_prior != 0);
  if (yamlGetDouble(yparams, "wheel_vel_noise_std", dtmp) && dtmp > 0.0) cfg.lio.wheel_vel_noise_std = dtmp;
  if (yamlGetDouble(yparams, "wheel_yaw_rate_noise_std", dtmp) && dtmp > 0.0) cfg.lio.wheel_yaw_rate_noise_std = dtmp;

  cfg.tile_map.tile_cache_dir = cache_dir;
  cfg.tile_map.map_voxel_leaf_m = std::max(0.05, voxel_res);

  SlamPipeline pipeline(cfg);
  cfg_wheel_fusion = cfg.lio.enable_wheel_fusion;
  if (yparams.count("lio_preset") && !yparams.at("lio_preset").empty()) {
    pipeline.applyLioPreset(yparams.at("lio_preset"));
  }

  const double min_r2 = cfg.lio.min_range_m * cfg.lio.min_range_m;
  const double max_r2 = cfg.lio.max_range_m * cfg.lio.max_range_m;

  BestRangeLiveMap live_map;
  live_map.init(std::max(0.08, voxel_res * 1.4), std::min(20.0, cfg.lio.max_range_m));
  std::vector<TrajPt> live_traj;
  live_traj.reserve(2048);
  std::vector<PointCloud> kf_ceil_clouds;

  int64_t lidar_seen = 0;
  int64_t processed_cnt = 0;
  size_t loops_accepted = 0;
  double first_scan_t = -1.0;
  double prev_scan_t = -1.0;
  double total_path_m = 0.0;
  bool has_prev_p = false;
  Vec3d prev_p{0.0, 0.0, 0.0};
  std::vector<double> proc_times;
  proc_times.reserve(4096);

  auto last_flush_wall = std::chrono::steady_clock::now();
  auto last_scan_wall = std::chrono::steady_clock::now();
  auto last_ctrl_wall = std::chrono::steady_clock::now();

  auto medianMs = [&]() -> double {
    if (proc_times.empty()) return 0.0;
    std::vector<double> tmp = proc_times;
    std::nth_element(tmp.begin(), tmp.begin() + tmp.size() / 2, tmp.end());
    return tmp[tmp.size() / 2];
  };

  auto runOneScan = [&](const PointCloud& scan) {
    // Poll live control file (speed / pause / stop)
    auto now_w = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now_w - last_ctrl_wall).count() >= 0.08) {
      readControlFile(control_file, ctrl);
      last_ctrl_wall = now_w;
    }
    while (ctrl.paused && !ctrl.stop) {
      writeStatus("paused", lidar_seen, total_scans,
                  first_scan_t >= 0 ? (scan.timestamp - first_scan_t) : 0.0, sim_dur_s,
                  live_map.pts.size(), pipeline.backend().keyframes().size(), loops_accepted,
                  medianMs(), total_path_m,
                  pipeline.lio().detectedImuAccInG() ? "g" : "m/s^2",
                  sel_lidar.name, sel_imu.name, cur_pose, "", "");
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      readControlFile(control_file, ctrl);
      last_scan_wall = std::chrono::steady_clock::now();
    }
    if (ctrl.stop) return;

    if (first_scan_t < 0.0) first_scan_t = scan.timestamp;

    // Pace scan according to bag dt / speed (stream mode is paced by the live simulator itself)
    if (!stream_mode && prev_scan_t >= 0.0 && ctrl.speed < 15.0) {
      const double dt_bag = std::max(0.0, std::min(1.0, scan.timestamp - prev_scan_t));
      const double target_wall = dt_bag / std::max(0.25, ctrl.speed);
      const double elapsed_wall =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - last_scan_wall).count();
      if (target_wall > elapsed_wall + 0.002) {
        std::this_thread::sleep_for(std::chrono::duration<double>(target_wall - elapsed_wall));
      }
    }
    prev_scan_t = scan.timestamp;
    last_scan_wall = std::chrono::steady_clock::now();

    const auto ts0 = std::chrono::steady_clock::now();
    const auto out = pipeline.processLidarScan(scan);
    const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - ts0).count();
    if (out.skipped_before_lio_init || !out.valid) return;

    ++processed_cnt;
    proc_times.push_back(ms);
    if (out.loop_closed_this_frame) {
      ++loops_accepted;
      // Rebuild live cloud from loop-closed PGO keyframes so the 3D map snaps cleanly!
      rebuildLiveVoxelsFromKeyframes(pipeline.backend().keyframes(), kf_ceil_clouds, live_map, live_traj);
    }
    if (has_prev_p) total_path_m += (out.map_body_pose.t - prev_p).norm();
    prev_p = out.map_body_pose.t;
    has_prev_p = true;

    const Vec3d mrpy = out.map_body_pose.rpy();
    cur_pose = {
        static_cast<float>(out.map_body_pose.t.x),
        static_cast<float>(out.map_body_pose.t.y),
        static_cast<float>(out.map_body_pose.t.z),
        static_cast<float>(mrpy.z),
    };
    live_traj.push_back(cur_pose);

    GtSample gs{};
    if (findGt(scan.timestamp, gs)) {
      const double ex = out.map_body_pose.t.x - static_cast<double>(gs.x);
      const double ey = out.map_body_pose.t.y - static_cast<double>(gs.y);
      const double e = std::sqrt(ex * ex + ey * ey);
      gt_err_cur = e;
      gt_err_sum += e;
      gt_err_sq += e * e;
      gt_err_max = std::max(gt_err_max, e);
      ++gt_err_n;
    }

    if (out.accepted_keyframe) {
      kf_ceil_clouds.push_back(out.ceiling_cloud);
      live_map.insertBodyCloud(out.map_body_pose, out.ground_cloud, 0);
      live_map.insertBodyCloud(out.map_body_pose, out.obstacle_cloud, 1);
      live_map.insertBodyCloud(out.map_body_pose, out.ceiling_cloud, 2);
    } else if (processed_cnt <= 15) {
      // Bootstrap initial map immediately; afterwards use keyframes only to avoid raw odometry wall smearing
      live_map.insertBodyCloud(out.map_body_pose, out.ground_cloud, 0);
      live_map.insertBodyCloud(out.map_body_pose, out.obstacle_cloud, 1);
    }

    now_w = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now_w - last_flush_wall).count() >= 0.25) {
      writeLiveCloudBin(cloud_path, live_map, live_traj);
      writeStatus("running", lidar_seen, total_scans,
                  scan.timestamp - first_scan_t, sim_dur_s,
                  live_map.pts.size(), pipeline.backend().keyframes().size(), loops_accepted,
                  medianMs(), total_path_m,
                  pipeline.lio().detectedImuAccInG() ? "g" : "m/s^2",
                  sel_lidar.name, sel_imu.name, cur_pose, "", "");
      last_flush_wall = now_w;
    }
  };

  std::deque<PointCloud> pending_scans;
  double latest_imu_t = -1.0;

  if (stream_mode) {
    writeStatus("running", 0, total_scans, 0.0, sim_dur_s, 0, 0, 0, 0.0, 0.0, "auto",
                sel_lidar.name, sel_imu.name, cur_pose, "", "");
    char magic[4] = {0, 0, 0, 0};
    if (!readStdinExact(magic, 4) || std::memcmp(magic, "RSS1", 4) != 0) {
      writeStatus("error", 0, 0, 0, 0, 0, 0, 0, 0, 0, "auto", sel_lidar.name, sel_imu.name, cur_pose, "",
                  "Invalid live sensor stream header (expected RSS1)");
      return 4;
    }
    std::vector<float> fbuf;
    while (!ctrl.stop) {
      uint8_t rtype = 0;
      if (!readStdinExact(&rtype, 1)) break;
      if (rtype == 1) {
        double v[7];
        if (!readStdinExact(v, sizeof(v))) break;
        ImuData imu;
        imu.timestamp = v[0];
        imu.gyro = {v[1], v[2], v[3]};
        imu.acc = {v[4], v[5], v[6]};
        pipeline.feedImu(imu);
        latest_imu_t = imu.timestamp;
        while (!ctrl.stop && !pending_scans.empty() && latest_imu_t >= pending_scans.front().timestamp + 0.105) {
          runOneScan(pending_scans.front());
          pending_scans.pop_front();
        }
      } else if (rtype == 2) {
        double t = 0.0;
        float gt[4];
        uint32_t n = 0;
        if (!readStdinExact(&t, 8) || !readStdinExact(gt, sizeof(gt)) || !readStdinExact(&n, 4)) break;
        if (n > 2000000u) break;
        fbuf.resize(static_cast<size_t>(n) * 5);
        if (!readStdinExact(fbuf.data(), fbuf.size() * sizeof(float))) break;
        PointCloud scan;
        scan.timestamp = t;
        scan.frame_id = sel_lidar.frame_id;
        scan.points.reserve(n);
        for (uint32_t i = 0; i < n; ++i) {
          const float* r = &fbuf[static_cast<size_t>(i) * 5];
          if (!std::isfinite(r[0]) || !std::isfinite(r[1]) || !std::isfinite(r[2])) continue;
          const double r2 = static_cast<double>(r[0]) * r[0] + static_cast<double>(r[1]) * r[1] +
                            static_cast<double>(r[2]) * r[2];
          if (r2 < min_r2 || r2 > max_r2) continue;
          Point3D pt;
          pt.x = r[0];
          pt.y = r[1];
          pt.z = r[2];
          pt.intensity = r[3];
          pt.offset_time = r[4];
          scan.points.push_back(pt);
        }
        if (std::isfinite(gt[0]) && std::isfinite(gt[1])) {
          gt_by_time[timeKeyUs(t)] = GtSample{gt[0], gt[1], gt[2], gt[3]};
        }
        ++lidar_seen;
        pending_scans.push_back(std::move(scan));
      } else if (rtype == 3) {
        double dur_hint = 0.0;
        if (!readStdinExact(&dur_hint, 8)) break;
        if (std::isfinite(dur_hint) && dur_hint > 0.5) {
          sim_dur_s = dur_hint;
          total_scans = static_cast<int64_t>(dur_hint * 10.0);
        }
      } else if (rtype == 4) {
        double wv[4];
        if (!readStdinExact(wv, sizeof(wv))) break;
        if (cfg.lio.enable_wheel_fusion) {
          WheelOdomData w;
          w.timestamp = wv[0];
          w.linear_vel = {wv[1], wv[2], 0.0};
          w.angular_vel = {0.0, 0.0, wv[3]};
          w.valid = std::isfinite(wv[1]) && std::isfinite(wv[2]) && std::isfinite(wv[3]);
          if (w.valid) pipeline.feedWheelOdom(w);
        }
      } else if (rtype == 9) {
        break;
      } else {
        std::cerr << "[stream] unknown record type " << static_cast<int>(rtype) << ", aborting stream\n";
        break;
      }
    }
    while (!ctrl.stop && !pending_scans.empty()) {
      runOneScan(pending_scans.front());
      pending_scans.pop_front();
    }
  } else {
  // Optional wheel odometry topic (nav_msgs/Odometry twist) when wheel fusion is enabled in the YAML profile
  int wheel_tid = -1;
  if (cfg.lio.enable_wheel_fusion) {
    const std::string wtopic = yparams.count("wheel_odom_topic") ? yparams.at("wheel_odom_topic") : std::string();
    for (const auto& ti : topics) {
      if (ti.count > 0 && !wtopic.empty() && ti.name == wtopic && ti.type.find("Odometry") != std::string::npos) {
        wheel_tid = ti.id;
      }
    }
  }
  sqlite3_prepare_v2(
      db,
      "SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN (?, ?, ?) AND timestamp <= ? ORDER BY timestamp ASC",
      -1, &st, nullptr);
  sqlite3_bind_int(st, 1, sel_lidar.id);
  sqlite3_bind_int(st, 2, sel_imu.id);
  sqlite3_bind_int(st, 3, wheel_tid);
  sqlite3_bind_int64(st, 4, t_end_ns);

  while (!ctrl.stop && sqlite3_step(st) == SQLITE_ROW) {
    const int tid = sqlite3_column_int(st, 0);
    const uint8_t* blob = static_cast<const uint8_t*>(sqlite3_column_blob(st, 2));
    const size_t blen = static_cast<size_t>(sqlite3_column_bytes(st, 2));
    if (!blob || blen == 0) continue;

    if (wheel_tid >= 0 && tid == wheel_tid) {
      WheelOdomData w;
      if (decodeCdrOdometryTwist(blob, blen, w) && w.valid) pipeline.feedWheelOdom(w);
      continue;
    }
    if (tid == sel_imu.id) {
      ImuData imu;
      if (decodeCdrImu(blob, blen, imu)) {
        pipeline.feedImu(imu);
        latest_imu_t = imu.timestamp;
        while (!ctrl.stop && !pending_scans.empty() && latest_imu_t >= pending_scans.front().timestamp + 0.105) {
          runOneScan(pending_scans.front());
          pending_scans.pop_front();
        }
      }
    } else if (tid == sel_lidar.id) {
      PointCloud scan;
      if (decodeCdrPointCloud2(blob, blen, min_r2, max_r2, scan)) {
        ++lidar_seen;
        pending_scans.push_back(std::move(scan));
      }
    }
  }
  while (!ctrl.stop && !pending_scans.empty()) {
    runOneScan(pending_scans.front());
    pending_scans.pop_front();
  }
  sqlite3_finalize(st);
  sqlite3_close(db);
  }

  // Final PGO optimization & crisp HD 3D PCD export
  std::string final_pcd_path;
  const auto& opt_kfs = pipeline.backend().keyframes();
  if (opt_kfs.size() >= 3) {
    pipeline.runFinalGlobalOptimization();
    const auto& post_kfs = pipeline.backend().keyframes();
    rebuildLiveVoxelsFromKeyframes(post_kfs, kf_ceil_clouds, live_map, live_traj);

    HdMapBuilderConfig hd_cfg;
    hd_cfg.voxel_leaf_m = std::max(0.05, voxel_res);
    HdMapBuilder hd_builder(hd_cfg);
    for (size_t ki = 0; ki < post_kfs.size(); ++ki) {
      const auto& kf = post_kfs[ki];
      hd_builder.addTrajectoryPose(kf.opt_pose);
      hd_builder.insertKeyframeCloud(kf.opt_pose, kf.body_ground_cloud, PointLabel::GROUND);
      hd_builder.insertKeyframeCloud(kf.opt_pose, kf.body_obstacle_cloud, PointLabel::OBSTACLE);
      if (ki < kf_ceil_clouds.size()) {
        hd_builder.insertKeyframeCloud(kf.opt_pose, kf_ceil_clouds[ki], PointLabel::CEILING);
      }
    }
    // Post-PGO keyframe trajectory accuracy vs simulator ground truth
    if (!gt_by_time.empty()) {
      double sq = 0.0, mx = 0.0;
      int64_t cnt = 0;
      for (const auto& kf : post_kfs) {
        GtSample g{};
        if (!findGt(kf.timestamp, g)) continue;
        const double ex = kf.opt_pose.t.x - static_cast<double>(g.x);
        const double ey = kf.opt_pose.t.y - static_cast<double>(g.y);
        const double e2 = ex * ex + ey * ey;
        sq += e2;
        mx = std::max(mx, std::sqrt(e2));
        ++cnt;
      }
      if (cnt > 0) {
        gt_final_rmse = std::sqrt(sq / static_cast<double>(cnt));
        gt_final_max = mx;
      }
    }

    PointCloud hd_cloud;
    hd_builder.exportAll(out_dir, &hd_cloud);
    final_pcd_path = out_dir + "/hd_map.pcd";
    if (!hd_cloud.points.empty()) {
      PcdIO::savePCD(final_pcd_path, hd_cloud, true);
    } else {
      pipeline.saveMapSnapshot(out_dir, "map");
      if (std::filesystem::exists(out_dir + "/map.pcd")) {
        final_pcd_path = out_dir + "/map.pcd";
      }
    }
  }

  writeLiveCloudBin(cloud_path, live_map, live_traj);
  const std::string final_state = ctrl.stop ? "stopped" : "completed";
  writeStatus(final_state, lidar_seen, total_scans,
              (prev_scan_t >= 0 && first_scan_t >= 0) ? (prev_scan_t - first_scan_t) : 0.0,
              sim_dur_s, live_map.pts.size(), pipeline.backend().keyframes().size(), loops_accepted,
              medianMs(), total_path_m,
              pipeline.lio().detectedImuAccInG() ? "g" : "m/s^2",
              sel_lidar.name, sel_imu.name, cur_pose, final_pcd_path, "");

  std::cout << "ROBUST_LIO_DONE state=" << final_state
            << " scans=" << processed_cnt << "/" << total_scans
            << " kfs=" << pipeline.backend().keyframes().size()
            << " loops=" << loops_accepted
            << " pts=" << live_map.pts.size()
            << " path_m=" << std::fixed << std::setprecision(2) << total_path_m
            << " pcd=" << final_pcd_path << "\n";
  return 0;
}
