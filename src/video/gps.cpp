#include "splatter360/app.hpp"
#include "splatter360/gpmf.hpp"
#include "splatter360/motion.hpp"
#include <cstdio>
#include <fstream>
#include <iomanip>
namespace s360 {
// GPS9 encodes calendar days from 2000-01-01 and seconds within the day.
// A no-fix device may repeat a stale date. Retain the raw fields only.
static std::string utc(const gps::Sample &s) {
  using namespace std::chrono;
  if (s.value[8] < 2 || s.value[5] < 0 || s.value[5] > 100000 ||
      s.value[6] < 0 || s.value[6] >= 86400)
    return {};
  year_month_day date{sys_days{year{2000} / 1 / 1} + days{int(s.value[5])}};
  int ms = int(s.value[6] * 1000 + .5);
  char buf[32];
  std::snprintf(buf, sizeof buf, "%04d-%02u-%02uT%02d:%02d:%02d.%03dZ",
                int(date.year()), unsigned(date.month()), unsigned(date.day()),
                ms / 3600000, ms / 60000 % 60, ms / 1000 % 60, ms % 1000);
  return buf;
}
Json exportTrack(const Options &o, bool positions) {
  auto f = openVideo(o);
  int id = -1;
  for (unsigned j = 0; j < f->nb_streams; j++) {
    auto stream = f->streams[j];
    if (stream->codecpar->codec_tag == MKTAG('g', 'p', 'm', 'd')) {
      if (id != -1)
        throw Failure(4, "Multiple GPMF streams");
      id = int(j);
    } else
      stream->discard = AVDISCARD_ALL;
  }
  if (id < 0)
    throw Failure(4, "No GoPro metadata stream");
  fs::create_directories(o.work);
  auto path = o.work / (positions ? "gps.csv" : "imu.csv");
  if (fs::exists(path) && (!o.overwrite || fs::equivalent(path, o.input)))
    throw Failure(2, "Refusing to overwrite sensor track");
  auto tmp = path;
  tmp += ".partial";
  if (fs::exists(tmp))
    throw Failure(2, "Sensor partial already exists");
  std::ofstream out(tmp, std::ios::binary);
  if (!out)
    throw Failure(7, "Cannot create sensor track");
  try {
    Json counts = Json::object();
    std::string first, last;
    if (!positions)
      out << "packet_pts,packet_duration,time_base_s,sensor,stamp_us,total_"
             "samples,count,components,scale,axes,raw_be_i16_hex\n"
          << std::setprecision(15);
    else
      out << "video_s,packet_pts,packet_duration,index,count,latitude_deg,"
             "longitude_deg,altitude_m,speed_2d_mps,speed_3d_mps,days_since_"
             "2000,"
             "seconds_of_day,dop,fix,altitude_reference,utc\n"
          << std::setprecision(15);
    auto del = [](AVPacket *p) { av_packet_free(&p); };
    std::unique_ptr<AVPacket, decltype(del)> p(av_packet_alloc(), del);
    if (!p)
      throw Failure(7, "Packet allocation failed");
    int rc, packets = 0, valid = 0, total = 0;
    auto stream = f->streams[id];
    double unit = av_q2d(stream->time_base);
    while ((rc = av_read_frame(f.get(), p.get())) >= 0) {
      if (p->stream_index == id) {
        ++packets;
        auto emit = [&](const gps::Sample &s) {
          if (p->pts != AV_NOPTS_VALUE && p->duration > 0)
            out << (double(p->pts) + double(s.index) * p->duration / s.count) *
                       unit;
          out << ',' << p->pts << ',' << p->duration << ',' << s.index << ','
              << s.count;
          for (auto x : s.value)
            out << ',' << x;
          out << ','
              << (s.altitude == "MSLV"   ? "MSLV"
                  : s.altitude == "WGS8" ? "WGS8"
                                         : "unknown")
              << ',';
          auto time = utc(s);
          if (!time.empty()) {
            if (first.empty())
              first = time;
            last = time;
          }
          out << time << '\n';
          ++total;
          if (s.value[8] >= 2)
            ++valid;
        };
        auto motion = [&](const gps::Motion &m) {
          out << p->pts << ',' << p->duration << ',' << unit << ',' << m.key
              << ',' << m.stamp << ',' << m.total << ',' << m.count << ','
              << m.size / 2 << ',' << m.scale << ',';
          if (m.axes.find_first_not_of("XYZxyz") == std::string_view::npos)
            out << m.axes;
          out << ',';
          constexpr char hex[] = "0123456789abcdef";
          std::string encoded(m.size * m.count * 2, '0');
          for (int j = 0; j < m.size * m.count; j++) {
            encoded[2 * j] = hex[m.data[j] >> 4];
            encoded[2 * j + 1] = hex[m.data[j] & 15];
          }
          out << encoded << '\n';
          std::string name(m.key);
          counts[name] = counts.value(name, 0LL) + m.count;
          total += m.count;
        };
        gps::parse(p->data, p->size, emit, motion, positions);
      }
      av_packet_unref(p.get());
    }
    if (rc != AVERROR_EOF)
      check(rc, 4, "Read GPMF");
    if (!total)
      throw Failure(4, positions ? "No supported GPS9 samples"
                                 : "No supported IMU samples");
    out.close();
    if (!out)
      throw Failure(7, "Cannot finish sensor track");
    fs::rename(tmp, path);
    if (!positions)
      return {{"file", "imu.csv"},
              {"packets", packets},
              {"samples", total},
              {"counts", counts},
              {"video_duration_s", f->duration / 1e6}};
    return {{"first_utc", first},  {"last_utc", last},
            {"file", "gps.csv"},   {"packets", packets},
            {"samples", total},    {"fixes", valid},
            {"time_base_s", unit}, {"video_duration_s", f->duration / 1e6}};
  } catch (...) {
    out.close();
    std::error_code ec;
    fs::remove(tmp, ec);
    throw;
  }
}
MotionPrior readMotion(const Options &o) {
  MotionPrior prior;
  if (!o.sensors && !o.vio)
    return prior;
  auto paths = o.sensorVideos;
  if (!o.fromRig)
    paths.push_back(o.input);
  double offset = 0;
  for (auto &path : paths) {
    Options source;
    source.input = path;
    auto f = openVideo(source);
    if (f->duration <= 0)
      throw Failure(4, "Missing sensor video duration");
    int id = -1;
    for (unsigned j = 0; j < f->nb_streams; j++) {
      auto st = f->streams[j];
      if (st->codecpar->codec_tag == MKTAG('g', 'p', 'm', 'd'))
        id = int(j);
      else
        st->discard = AVDISCARD_ALL;
    }
    if (id >= 0) {
      auto del = [](AVPacket *p) { av_packet_free(&p); };
      std::unique_ptr<AVPacket, decltype(del)> p(av_packet_alloc(), del);
      if (!p)
        throw Failure(7, "Motion packet allocation failed");
      double unit = av_q2d(f->streams[id]->time_base);
      int rc;
      while ((rc = av_read_frame(f.get(), p.get())) >= 0) {
        if (p->stream_index == id && p->pts != AV_NOPTS_VALUE &&
            p->duration > 0) {
          auto time = [&](int i, int count) {
            return offset +
                   (double(p->pts) + double(i) * p->duration / count) * unit;
          };
          auto speed = [&](const gps::Sample &s) {
            prior.addSpeed(time(s.index, s.count), s.value[3], s.value[7],
                           int(s.value[8]));
          };
          auto gyro = [&](const gps::Motion &m) {
            bool acc = o.vio && m.key == "ACCL";
            if ((!acc && m.key != "GYRO") || m.size != 6 || !m.scale)
              return;
            for (int i = 0; i < m.count; i++) {
              double norm = 0;
              std::array<float, 3> raw{};
              for (int j = 0; j < 3; j++) {
                double x =
                    int16_t(gps::u16(m.data + 6 * i + 2 * j)) / double(m.scale);
                raw[j] = float(x);
                norm += x * x;
              }
              if (acc) {
                if (m.axes == "ZXY" && norm < 40000)
                  prior.accel.push_back(
                      {time(i, m.count), {raw[1], raw[0], raw[2]}});
                continue;
              }
              prior.addGyro(time(i, m.count), norm);
              if ((o.gyroAlign || o.vio) && m.axes == "ZXY" && norm < 1600)
                prior.rates.push_back(
                    {time(i, m.count), {raw[1], raw[0], raw[2]}});
            }
          };
          for (bool positions : {true, false}) {
            try {
              gps::parse(p->data, p->size, speed, gyro, positions);
            } catch (const std::runtime_error &) {
              if (o.fromRig)
                throw;
              return {};
            }
          }
        }
        av_packet_unref(p.get());
      }
      if (rc != AVERROR_EOF)
        throw Failure(4, "Motion stream read error");
    }
    offset += f->duration / 1e6;
  }
  return prior;
}
} // namespace s360
