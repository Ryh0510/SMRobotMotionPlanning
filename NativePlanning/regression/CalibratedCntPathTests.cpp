#include <NativePlanning/ProjectMotionPlanning/CalibratedCntPath.h>
#include <QCoreApplication>
#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <iostream>
#include <stdexcept>
using namespace rws_native_program;
namespace {
void require(bool ok,const char* text) {if(!ok)throw std::runtime_error(text);std::cout<<"PASS "<<text<<'\n';}
}
int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        if(argc!=2)throw std::runtime_error("Expected Python oracle fixture path");
        QFile oracle(QString::fromLocal8Bit(argv[1]));require(oracle.open(QIODevice::ReadOnly),"Oracle fixture opens");
        const auto cases=QJsonDocument::fromJson(oracle.readAll()).array();
        double maxQ=0,maxP=0,maxR=0;
        for(const auto& entry:cases) {
            const auto c=entry.toObject();const auto predicted=CalibratedCntPath::predict(c["window"].toInt(),c["speed"].toDouble(),c["cnt"].toDouble());
            for(const auto& entry:c["points"].toArray()) {
                const auto p=entry.toObject();const auto i=std::size_t(p["i"].toInt());const auto q=p["q_rad"].toArray(),pose=p["pose"].toArray();
                for(int j=0;j<6;++j)maxQ=std::max(maxQ,std::abs(q[j].toDouble()-predicted.joints[i][j]));
                Eigen::Matrix4d expected;
                for(int r=0;r<4;++r)for(int s=0;s<4;++s)expected(r,s)=pose[r].toArray()[s].toDouble();
                maxP=std::max(maxP,(expected.topRightCorner<3,1>()-predicted.poses[i].translation()).norm());
                maxR=std::max(maxR,(expected.topLeftCorner<3,3>()-predicted.poses[i].rotation()).norm());
            }
        }
        require(cases.size()>=15 && maxQ<1e-11 && maxP<1e-11 && maxR<1e-11,"Native joint interpolation and coupled FK agree with frozen Python model");
        std::cout<<"ORACLE_MAX radians="<<maxQ<<" metres="<<maxP<<" rotation="<<maxR<<'\n';
        for(std::size_t window=0;window<3;++window) {
            auto controls=CalibratedCntPath::controls(window,500,100);std::size_t corners=0;ProgramDemoCalibration report;
            const auto samples=ProgramDemoTrajectory::sample(controls,30,corners,{},&report);
            require(report.appliedWindows==1 && report.calibratedSamples>2500,"Each known window selects the calibrated path");
            require(samples.front().point.tcpPose.matrix().isApprox(controls.front().pose.matrix(),1e-12) &&
                samples.back().point.tcpPose.matrix().isApprox(controls.back().pose.matrix(),1e-12),"Window endpoints remain exact");
            for(std::size_t i=1;i<samples.size();++i) {
                if(samples[i].point.time<=samples[i-1].point.time || samples[i].move<samples[i-1].move ||
                    !samples[i].point.tcpPose.matrix().allFinite())throw std::runtime_error("Invalid calibrated sample ordering");
            }
            controls[8].pose.translation().x()+=.001;
            ProgramDemoTrajectory::sample(controls,30,corners,{},&report);require(report.appliedWindows==0,"Changed control geometry rejects the stored curve");
            controls=CalibratedCntPath::controls(window,500,100);controls[8].pose.rotate(Eigen::AngleAxisd(.01,Eigen::Vector3d::UnitX()));
            ProgramDemoTrajectory::sample(controls,30,corners,{},&report);require(report.appliedWindows==0,"Changed control orientation rejects the stored curve");
            controls=CalibratedCntPath::controls(window,500,100);controls[8].fine=true;
            ProgramDemoTrajectory::sample(controls,30,corners,{},&report);require(report.appliedWindows==0,"An interior FINE is preserved");
            controls=CalibratedCntPath::controls(window,500,100);
            auto badFk=[](const std::vector<double>&){return Eigen::Isometry3d::Identity();};
            ProgramDemoTrajectory::sample(controls,30,corners,{},&report,badFk);
            require(report.appliedWindows==0 && report.incompatibleModel==1,"Wrong robot/tool/frame cannot activate the calibration");
            controls=CalibratedCntPath::controls(window,500,60);
            ProgramDemoTrajectory::sample(controls,30,corners,{},&report);
            require(report.appliedWindows==0 && report.outsideDomain==1,"Sparse CNT nodes do not extrapolate beyond measured speeds");
            bool stopped=false;try{ProgramDemoTrajectory::sample(controls,30,corners,[]{return true;},&report);}catch(...){stopped=true;}
            require(stopped,"STOP still cancels calibrated preparation");
        }
        return 0;
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
