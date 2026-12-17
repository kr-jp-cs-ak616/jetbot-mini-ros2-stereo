#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <rtabmap/core/Compression.h>
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/Signature.h>

namespace fs = std::filesystem;

struct Frame {
    int id;
    double stamp;
    std::string label;
    cv::Mat left;
    cv::Mat right;
};

int main(int argc, char ** argv)
{
    if (argc != 4) {
        std::cerr << "Usage: add_camera_nodes MESH_DB FRAME_FOLDER NEW_DB\n";
        return 2;
    }
    const fs::path folder(argv[2]), output(argv[3]);
    const auto staging = fs::path(output.string() + ".building");
    try {
        if (fs::exists(output) || fs::exists(staging))
            throw std::runtime_error("Output or staging database already exists");
        std::ifstream manifest(folder / "nodes.txt");
        double fx, fy, cx, cy, baseline;
        if (!(manifest >> fx >> fy >> cx >> cy >> baseline) ||
            !(fx > 0 && fy > 0 && baseline > 0 && std::isfinite(cx) && std::isfinite(cy)))
            throw std::runtime_error("Invalid rectified stereo calibration");

        std::vector<Frame> frames;
        Frame frame;
        double previousStamp = 0;
        while (manifest >> frame.id >> frame.stamp >> frame.label) {
            if (frame.id != int(frames.size()) + 1 || !std::isfinite(frame.stamp) || frame.stamp <= previousStamp)
                throw std::runtime_error("Invalid frame ID or capture time");
            const auto prefix = std::to_string(frame.id);
            frame.left = cv::imread((folder / (prefix + "-left.png")).string());
            frame.right = cv::imread((folder / (prefix + "-right.png")).string());
            if (frame.left.empty() || frame.right.empty() || frame.left.size() != frame.right.size() ||
                (!frames.empty() && frames.front().left.size() != frame.left.size()))
                throw std::runtime_error("Missing or mismatched stereo images for node " + prefix);
            previousStamp = frame.stamp;
            frames.push_back(frame);
        }
        if (frames.empty() || !manifest.eof())
            throw std::runtime_error("Invalid or empty frame manifest");

        fs::copy_file(argv[1], staging);
        auto db = std::unique_ptr<rtabmap::DBDriver>(rtabmap::DBDriver::create());
        if (!db || !db->openConnection(staging.string()))
            throw std::runtime_error("Cannot open the staged mesh database");
        using MeshFaces = std::vector<std::vector<std::vector<RTABMAP_PCL_INDEX>>>;
        MeshFaces originalPolygons;
        const auto originalCloud = db->loadOptimizedMesh(&originalPolygons);
        std::set<int> ids;
        db->getAllNodeIds(ids);
        if (originalCloud.empty() || originalPolygons.empty() || !ids.empty())
            throw std::runtime_error("Input must be a mesh-only database");

        const rtabmap::StereoCameraModel calibration(
            fx, fy, cx, cy, baseline,
            rtabmap::Transform(0,0,1,0, -1,0,0,0, 0,-1,0,0),
            frames.front().left.size());
        for (const auto & item : frames) {
            // A null pose keeps these observation nodes separate from the surveyed map geometry.
            const rtabmap::SensorData data(rtabmap::compressImage2(item.left,".png"),
                                          rtabmap::compressImage2(item.right,".png"),
                                          calibration, item.id, item.stamp);
            db->asyncSave(new rtabmap::Signature(item.id, 0, 0, item.stamp, item.label,
                                                rtabmap::Transform(), rtabmap::Transform(), data));
        }
        db->emptyTrashes();
        db->closeConnection();

        if (!db->openConnection(staging.string(), false, true))
            throw std::runtime_error("Cannot reopen the output database");
        db->getAllNodeIds(ids);
        if (ids.size() != frames.size())
            throw std::runtime_error("Incorrect number of saved camera nodes");
        for (const auto & expected : frames) {
            auto signature = std::unique_ptr<rtabmap::Signature>(db->loadSignature(expected.id));
            if (!signature || signature->getLabel() != expected.label || !signature->getPose().isNull())
                throw std::runtime_error("Mismatched saved camera node");
            db->loadNodeData(*signature);
            auto & data = signature->sensorData();
            data.uncompressData();
            if (data.imageRaw().empty() || data.depthOrRightRaw().empty() ||
                data.stereoCameraModels().size() != 1 ||
                cv::norm(data.imageRaw(), expected.left, cv::NORM_INF) != 0 ||
                cv::norm(data.depthOrRightRaw(), expected.right, cv::NORM_INF) != 0)
                throw std::runtime_error("Stereo frame image read-back mismatch");
        }
        MeshFaces storedPolygons;
        const auto storedCloud = db->loadOptimizedMesh(&storedPolygons);
        if (originalPolygons != storedPolygons || originalCloud.type() != storedCloud.type() ||
            originalCloud.size() != storedCloud.size() ||
            std::memcmp(originalCloud.ptr(), storedCloud.ptr(), originalCloud.total()*originalCloud.elemSize()) != 0)
            throw std::runtime_error("Surveyed mesh data changed");
        db->closeConnection();
        fs::rename(staging, output);
        std::cout << "Verified " << frames.size() << " stereo nodes and " << storedCloud.total()
                  << " unchanged mesh vertices.\n";
    }
    catch (const std::exception & e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
