#include <ProjectMotionPlanning/FanucTrajectoryExport.h>
#include <ProjectMotionPlanning/FanucProgramSampling.h>
#include <ProjectMotionPlanning/CylinderRasterTemplate.h>
#include <SimulationProject/ProjectDocument.h>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <locale>
#include <regex>
#include <stdexcept>

namespace
{
    constexpr double pi = 3.14159265358979323846;
    void require(bool value, const std::string& message)
    {
        if(!value) throw std::runtime_error(message);
    }

    Eigen::Isometry3d poseFor(const std::vector<double>& q)
    {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        pose.translation() = Eigen::Vector3d(q[0], q[1], q[2]);
        pose.linear() = (Eigen::AngleAxisd(q[5], Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(q[4], Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(q[3], Eigen::Vector3d::UnitX())).toRotationMatrix();
        return pose;
    }

    struct CommaDecimal : std::numpunct<char> { char do_decimal_point() const override { return ','; } };
}

int main(int argc, char** argv)
{
    try {
        if(argc == 2) {
            using namespace motion_planning;
            simulation_project::ProjectDocument document;
            simulation_project::RobotDesc robot;
            robot.id = "panda";
            robot.sourceType = "urdf";
            robot.sourcePath = argv[1];
            robot.initialJoints = {{"panda_joint1", .1}, {"panda_joint2", -.45}, {"panda_joint3", .1},
                {"panda_joint4", -1.6}, {"panda_joint5", .1}, {"panda_joint6", 1.35}, {"panda_joint7", .4},
                {"turntable_joint", 0}};
            document.robots.push_back(robot);
            std::string message;
            const auto model = ProjectCoordinatedKinematics::create(
                document, std::filesystem::path(argv[1]).parent_path(), robot.id, "", "", message);
            require(bool(model.forward), message);
            require(model.armJointCount == 7 && model.jointNames.size() == 8 &&
                model.jointNames.back() == "turntable_joint", "Panda and turntable axis order");
            auto cylinder = makeCylinderRaster(model);
            const auto& prescribed = cylinder.options.externalPositions;
            require(cylinder.source.cartesianControlPoints.points.size() == prescribed.size() &&
                std::abs(std::abs(prescribed.back()[0] - prescribed.front()[0]) - 2 * pi) < 1e-9,
                "Raster must cover a full table revolution");

            StoredMotionPlan source;
            source.id = "reachable_panda";
            source.robotId = robot.id;
            CoordinatedIkOptions options;
            options.externalPolicy = ExternalAxisPolicy::Prescribed;
            for(int i = 0; i < 4; ++i) {
                auto joints = model.seed;
                joints[0] += .005 * i;
                joints.back() -= .01 * i;
                const auto frames = model.forward(joints);
                robottrajectory::TimedCartesianPoint point;
                point.time = i * .1;
                point.tcpPose = frames.worldWorkpiece.inverse() * frames.worldTcp;
                source.cartesianControlPoints.points.push_back(point);
                options.externalPositions.push_back({joints.back()});
            }
            const auto result = CoordinatedTrajectoryInverseKinematics::solve(source, model, options);
            require(result.success, result.message);
            require(result.plan.trajectory.points.size() >= 4 &&
                std::abs(result.plan.trajectory.points.back().q.back() + .03) < 1e-8,
                "Joint path did not retain the requested external-axis positions");
            if(std::getenv("RS_REQUIRE_COORDINATED_GPU")) {
                options.useGpu = true;
                const auto accelerated = CoordinatedTrajectoryInverseKinematics::solve(source, model, options);
                require(accelerated.success, accelerated.message);
                require(accelerated.gpuBatches > 0, accelerated.diagnostics.empty() ?
                    "No coordinated CUDA batch executed" : accelerated.diagnostics.front().message);
                require(accelerated.plan.trajectory.points.back().q.size() == model.jointNames.size() &&
                    std::abs(accelerated.plan.trajectory.points.back().q.back() + .03) < 1e-8,
                    "Coordinated CUDA path lost the requested turntable motion");
                std::cout << "Coordinated CUDA batches: " << accelerated.gpuBatches << '\n';
            }
            if(std::getenv("RS_TEST_FULL_CYLINDER")) {
                cylinder.options.useGpu = true;
                const auto raster = CoordinatedTrajectoryInverseKinematics::solve(cylinder.source, model, cylinder.options);
                require(raster.success, raster.message);
                require(std::abs(std::abs(raster.plan.trajectory.points.back().q.back() - model.seed.back()) - 2 * pi) < 1e-9,
                    "The joint trajectory must preserve a full table revolution");
                std::cout << raster.message << '\n';
            }
            std::cout << result.message << '\n';
            return 0;
        }
        motion_planning::StoredMotionPlan plan;
        plan.jointNames = {"J1", "J2", "J3", "J4", "J5", "J6"};
        for(int i = 0; i < 1007; ++i) {
            robottrajectory::TimedJointPoint point;
            point.time = i * 0.1;
            // Exercise turns, both WPR solutions, near singularities and exact poles.
            point.q = {1.1234567 + i * 0.001, -.2000004, .4, 3.2 + i * .007, -.8 + i * .017, -.5 + i * .013};
            if(i < 6) point.q[4] = (i % 2 ? -1 : 1) * pi / 2 + (i / 2) * 1e-11;
            plan.trajectory.points.push_back(point);
        }
        motion_planning::FanucTrajectoryExportOptions options;
        options.mapIrb4600StoredJointSigns = true;
        std::size_t evaluated = 0;
        options.worldTcpForwardKinematics = [&](const std::vector<double>& q) -> Eigen::Isometry3d {
            auto expected = plan.trajectory.points.at(evaluated++).q;
            for(int j : {0, 3, 4, 5}) expected[j] = -expected[j];
            require(q == expected, "Stored signs mapped exactly once; turns never wrapped");
            return poseFor(q);
        };
        const auto originalLocale = std::locale();
        std::locale::global(std::locale(originalLocale, new CommaDecimal));
        const auto result = motion_planning::ProjectFanucTrajectoryExporter::generate(plan, options);
        std::locale::global(originalLocale);
        require(result.success, result.error);
        require(result.pointCount == 1007 && evaluated == 1007, "Export all original rows");
        require(result.program.find("/PROG  JHA\r\n/ATTR\r\n") == 0, "JHA program header");
        require(result.program.find("LINE_COUNT\t= 1009;\r\n") != std::string::npos, "Actual MN line count");
        require(result.program.find("1009:  L P[1007] 400mm/sec CNT100") != std::string::npos, "Final instruction");
        require(result.program.find("/END\r\n") == result.program.size() - 6, "Complete trailer");
        for(std::size_t i = 0; i < result.program.size(); ++i) {
            require(static_cast<unsigned char>(result.program[i]) < 128, "ASCII program without BOM");
            if(result.program[i] == '\n') require(i && result.program[i-1] == '\r', "CRLF line endings");
        }
        const std::regex position(R"(P\[(\d+)\]\{\s+GP1:\s+UF : 2, UT : 1,\s+CONFIG : 'N U T, 0, 0, 0',\s+X = ([\-0-9.]+)  mm,\s+Y = ([\-0-9.]+)  mm,\s+Z = ([\-0-9.]+)  mm,\s+W = ([\-0-9.]+) deg,\s+P = ([\-0-9.]+) deg,\s+R = ([\-0-9.]+) deg\s+\};)");
        std::size_t count = 0;
        for(auto it = std::sregex_iterator(result.program.begin(), result.program.end(), position); it != std::sregex_iterator(); ++it) {
            const auto& match = *it;
            require(std::stoul(match[1]) == count + 1, "Sequential position references");
            std::vector<double> q(6);
            for(int j = 0; j < 6; ++j) q[j] = std::stod(match[j+2]) * (j < 3 ? .001 : pi / 180.0);
            const auto actual = poseFor(q);
            auto input = plan.trajectory.points[count].q;
            for(int j : {0, 3, 4, 5}) input[j] = -input[j];
            const auto expected = poseFor(input);
            require((actual.translation() - expected.translation()).norm() <= 9e-7, "XYZ mm accuracy");
            require(Eigen::AngleAxisd(expected.linear().transpose() * actual.linear()).angle() < 3e-5,
                "WPR rotation reconstruction, including positive and negative gimbal lock");
            ++count;
        }
        require(count == result.pointCount, "Parse every POS record");
        motion_planning::StoredMotionPlan cartesian;
        for(const auto& point : plan.trajectory.points) {
            auto q = point.q;
            for(int j : {0, 3, 4, 5}) q[j] = -q[j];
            cartesian.cartesianControlPoints.points.emplace_back();
            auto& target = cartesian.cartesianControlPoints.points.back();
            target.time = point.time; target.tcpPose = poseFor(q);
        }
        // The configured FK deliberately fails if called again. Direct Cartesian
        // export must use only target poses, even if joint-related options are set.
        const auto direct = motion_planning::ProjectFanucTrajectoryExporter::generateCartesian(cartesian, options);
        require(direct.success && direct.program == result.program && evaluated == 1007,
            "Cartesian path shares CDF WPR/template/poles and never calls FK");
        motion_planning::FanucTrajectoryExportOptions tuned;
        auto shortPath = cartesian;
        shortPath.cartesianControlPoints.points.resize(3);
        shortPath.cartesianControlPoints.points[1].linearSpeed = 0.275;
        tuned.pointCnt = {0, 72, 0};
        tuned.preserveCartesianSpeed = true;
        const auto tunedResult = motion_planning::ProjectFanucTrajectoryExporter::generateCartesian(shortPath, tuned);
        require(tunedResult.success && tunedResult.program.find("275mm/sec CNT72") != std::string::npos &&
            tunedResult.program.find("P[3] 400mm/sec CNT0") != std::string::npos,
            "Customized CNT values and command speed were not retained.");
        tuned.pointCnt[1] = 101;
        require(!motion_planning::ProjectFanucTrajectoryExporter::generateCartesian(shortPath, tuned).success,
            "Out-of-range CNT was accepted.");

        const std::vector<Eigen::Vector3d> anchors{{0, 0, 0}, {.1, 0, 0}, {.1, .1, 0}, {.2, .1, 0}};
        motion_planning::StoredMotionPlan corner;
        for(const auto& anchor : anchors) {
            robottrajectory::TimedCartesianPoint point;
            point.tcpPose.translation() = anchor;
            corner.cartesianControlPoints.points.push_back(point);
        }
        corner.optimizationMetadata = R"({"fanuc_ls":{"moves":[
            {"speed_mm_s":500,"termination":"FINE"},{"speed_mm_s":500,"termination":"CNT100"},
            {"speed_mm_s":500,"termination":"FINE"},{"speed_mm_s":500,"termination":"CNT100"}]}})";
        const auto linear = motion_planning::sampleFanucProgram(corner, 30, false);
        const auto blended = motion_planning::sampleFanucProgram(corner, 30, true);
        const auto reaches = [](const auto& path, const auto& target) {
            return std::any_of(path.points.begin(), path.points.end(),
                [&](const auto& point) { return point.tcpPose.translation().isApprox(target, 1e-9); });
        };
        require(reaches(linear, anchors[1]) && !reaches(blended, anchors[1]), "CNT corner blend was not applied.");
        require(reaches(blended, anchors[2]) && blended.points.back().tcpPose.translation().isApprox(anchors.back()),
            "FINE or final pose changed during CNT sampling.");

        motion_planning::StoredMotionPlan crossing;
        for(int i=0;i<81;++i) {
            robottrajectory::TimedCartesianPoint point;point.time=i*.1;
            point.tcpPose=poseFor({0,0,0,(170+i*.25)*pi/180,.3,(170+i*.25)*pi/180});
            crossing.cartesianControlPoints.points.push_back(point);
        }
        const auto continuous=motion_planning::ProjectFanucTrajectoryExporter::generateCartesian(crossing);
        require(continuous.success,continuous.error);std::vector<double> previousAngles;
        for(auto it=std::sregex_iterator(continuous.program.begin(),continuous.program.end(),position);it!=std::sregex_iterator();++it) {
            std::vector<double> angles;for(int j=0;j<3;++j)angles.push_back(std::stod((*it)[j+5]));
            if(!previousAngles.empty())for(int j=0;j<3;++j)require(std::abs(angles[j]-previousAngles[j])<1,"Artificial WPR flip across +/-180 degrees");
            previousAngles=angles;
        }
        require(!previousAngles.empty(),"Continuous WPR test parsed no positions");
        auto invalidCartesian = cartesian;
        invalidCartesian.cartesianControlPoints.points.back().tcpPose.translation().x() = std::numeric_limits<double>::infinity();
        const auto rejected = motion_planning::ProjectFanucTrajectoryExporter::generateCartesian(invalidCartesian, options);
        require(!rejected.success && rejected.program.empty() && rejected.pointCount == 0, "Invalid final Cartesian point rejected atomically");
        invalidCartesian = cartesian;
        invalidCartesian.cartesianControlPoints.points.back().tcpPose.linear() *= -1;
        require(!motion_planning::ProjectFanucTrajectoryExporter::generateCartesian(invalidCartesian, options).success,
            "Reject reflected Cartesian orientation");
        invalidCartesian = cartesian;
        invalidCartesian.cartesianControlPoints.points.back().time = std::numeric_limits<double>::quiet_NaN();
        require(!motion_planning::ProjectFanucTrajectoryExporter::generateCartesian(invalidCartesian, options).success, "Reject invalid Cartesian time");
        invalidCartesian.cartesianControlPoints.points.clear();
        require(!motion_planning::ProjectFanucTrajectoryExporter::generateCartesian(invalidCartesian, options).success, "Reject empty Cartesian path");
        options.mapIrb4600StoredJointSigns = false;
        options.worldTcpForwardKinematics = poseFor;
        const auto reject = [&](const auto& input, const auto& settings) {
            const auto bad = motion_planning::ProjectFanucTrajectoryExporter::generate(input, settings);
            require(!bad.success && bad.program.empty() && bad.pointCount == 0 && !bad.error.empty(), "Reject atomically");
        };
        auto bad = plan;
        bad.trajectory.points.back().q[0] = std::numeric_limits<double>::quiet_NaN(); reject(bad, options);
        bad = plan; bad.trajectory.points.back().q.pop_back(); reject(bad, options);
        bad = plan; bad.trajectory.points.back().time = std::numeric_limits<double>::infinity(); reject(bad, options);
        bad = plan; bad.jointNames.back() = bad.jointNames.front(); reject(bad, options);
        bad = plan; bad.trajectory.points.clear(); reject(bad, options);
        auto invalid = options; invalid.worldTcpForwardKinematics = {}; reject(plan, invalid);
        invalid = options; invalid.programName = "BAD\r\n/MN"; reject(plan, invalid);
        invalid = options; invalid.programName = "LONG_NAME"; reject(plan, invalid);
        invalid = options; invalid.worldTcpForwardKinematics = [](const auto&) -> Eigen::Isometry3d {
            Eigen::Isometry3d pose = Eigen::Isometry3d::Identity(); pose.linear()(0,0) = -1; return pose;
        }; reject(plan, invalid);
        invalid.worldTcpForwardKinematics = [](const auto&) -> Eigen::Isometry3d { throw std::runtime_error("FK failed"); };
        reject(plan, invalid);
        // Check the non-ABB path, custom legal name, and cancellation-free generation.
        bad = plan; bad.trajectory.points.resize(1); bad.trajectory.points[0].q = {.1,.2,.3,0,0,0};
        options.programName = "TEST_123";
        const auto simple = motion_planning::ProjectFanucTrajectoryExporter::generate(bad, options);
        require(simple.success && simple.program.find("/PROG  TEST_123") == 0 &&
            simple.program.find("X = 100.000  mm") != std::string::npos &&
            simple.program.find("W = 0.000 deg,\tP = 0.000 deg,\tR = 0.000 deg") != std::string::npos,
            "Non-ABB axes and canonical identity orientation");
        std::cout << "FANUC LS: all rows, names, template, units, WPR/poles, signs/turns, locale and invalid input passed.\n";
        return 0;
    } catch(const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
