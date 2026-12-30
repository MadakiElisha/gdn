// scan_geometry_dump (R3.6a): every lidar scan's geometry in a bag, as a csv, measured as
// GDN's odometry health measures it (gdn/scan_geometry.hpp, through run_log.hpp's
// MeasureLivox: the node and gdn_replay --lidar-bag use the same). What FAST-LIO2 had to
// work with, scored beside it and OpenVINS by tools/watch_score.py on a flight where GDN
// took neither.
//
//   scan_geometry_dump BAG OUT.csv [--topic=/livox/lidar]
//
// BAG: a tools/run_scenario.py sitl_bag (mcap). OUT.csv, one row a scan:
//   recv_s   the bag's receive time (s, unix)
//   stamp_s  the scan's own stamp (s, the sensors' clock)
//   points, planes, info0, info1, info2   gdn::ScanGeometry (info ascending: info0 is the
//            weakest direction, what odom_min_info gates on)
// Exit 0 with at least one scan, 1 with none, 2 on an error.

#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <cstdio>
#include <exception>
#include <string>

#include "run_log.hpp"

#ifdef GDN_HAVE_LIVOX
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

int main(int argc, char** argv) {
    std::string bag, out, topic = "/livox/lidar";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a.rfind("--topic=", 0) == 0)
            topic = a.substr(8);
        else if (a.rfind("--", 0) != 0 && bag.empty())
            bag = a;
        else if (a.rfind("--", 0) != 0 && out.empty())
            out = a;
        else {
            std::printf("usage: scan_geometry_dump BAG OUT.csv [--topic=/livox/lidar]\n");
            return 2;
        }
    }
    if (bag.empty() || out.empty()) {
        std::printf("usage: scan_geometry_dump BAG OUT.csv [--topic=/livox/lidar]\n");
        return 2;
    }
#ifndef GDN_HAVE_LIVOX
    std::printf("ERROR: built without the Livox messages\n");
    return 2;
#else
    rosbag2_cpp::Reader reader;
    try {
        rosbag2_storage::StorageOptions so;
        so.uri = bag;
        so.storage_id = "mcap";
        reader.open(so);
        rosbag2_storage::StorageFilter f;
        f.topics = {topic};
        reader.set_filter(f);
    } catch (const std::exception& e) {
        std::printf("ERROR: cannot open %s: %s\n", bag.c_str(), e.what());
        return 2;
    }
    std::FILE* csv = std::fopen(out.c_str(), "w");
    if (csv == nullptr) {
        std::printf("ERROR: cannot write %s\n", out.c_str());
        return 2;
    }
    std::fprintf(csv, "recv_s,stamp_s,points,planes,info0,info1,info2\n");
    rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> ser;
    long n = 0;
    while (reader.has_next()) {
        const auto m = reader.read_next();
        rclcpp::SerializedMessage s(*m->serialized_data);
        livox_ros_driver2::msg::CustomMsg c;
        ser.deserialize_message(&s, &c);
        const gdn::ScanGeometry g = gdn::MeasureLivox(c);
        std::fprintf(csv, "%.6f,%.6f,%u,%u,%.6g,%.6g,%.6g\n", 1e-9 * static_cast<double>(m->recv_timestamp),
                     gdn::StampS(c.header.stamp), g.points, g.planes, g.info[0], g.info[1], g.info[2]);
        ++n;
    }
    std::fclose(csv);
    std::printf("scan_geometry_dump: %ld scans of %s from %s into %s\n", n, topic.c_str(), bag.c_str(), out.c_str());
    return n > 0 ? 0 : 1;
#endif
}
