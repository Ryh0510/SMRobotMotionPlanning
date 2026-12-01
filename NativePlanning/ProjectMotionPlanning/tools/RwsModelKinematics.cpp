#include <NativePlanning/MotionPlanningCore/ModelJointCoupling.h>
#include <RobotIO/IRobotLoader.h>
#include <RobotInstance/RobotInstance.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>

// Read-only model/FK probe. Joint inputs/outputs are model generalized coordinates
// in radians; poses are world transforms in metres. It never opens a GUI station.
int run(const std::filesystem::path& robotPath,const std::filesystem::path& inputPath,const std::filesystem::path& outputPath)
{
    nlohmann::json output;
    try {
        const auto path=std::filesystem::absolute(robotPath);
        auto models=IRobotLoader::get_robots(RobotType::URDFRobot,path.u8string());
        if(models.size()!=1) throw std::runtime_error("Exactly one model is required.");
        auto& model=models.front();
        const auto coupling=rws_native_planning::ModelJointCoupling::load(model,path);
        robotinstance::RobotInstance instance(model,"joint-coupling-fk-probe");
        std::ifstream input(inputPath);nlohmann::json request;input>>request;
        output={{"success",true},{"model",model.name},{"coupled",bool(coupling)},
            {"coordinate_convention",coupling?coupling->convention():"urdf_serial"},{"rows",nlohmann::json::array()}};
        for(const auto& item:request.at("joints_rad")) {
            const auto q=item.get<std::vector<double>>();
            if(q.size()!=model.dof()) throw std::runtime_error("Joint count mismatch.");
            instance.setJoints(q);rws_native_planning::ModelJointCoupling::update(instance);
            nlohmann::json row={{"joints_rad",instance.getState().q},{"links",nlohmann::json::object()}};
            for(const auto& name:model.linkNames) {
                const auto& transform=instance.getLinkTransform(name);
                std::vector<std::vector<double>> matrix(4,std::vector<double>(4));
                for(int r=0;r<4;++r)for(int c=0;c<4;++c)matrix[r][c]=transform.matrix()(r,c);
                row["links"][name]=matrix;
            }
            output["rows"].push_back(std::move(row));
        }
    }catch(const std::exception& e){output={{"success",false},{"error",e.what()}};}
    std::ofstream file(outputPath);file<<output.dump(2)<<'\n';
    return file && output.value("success",false)?0:1;
}

#ifdef _WIN32
int wmain(int argc,wchar_t** argv)
{
    if(argc!=4) return 2;
    return run(std::filesystem::path(argv[1]),std::filesystem::path(argv[2]),std::filesystem::path(argv[3]));
}
#else
int main(int argc,char** argv)
{
    if(argc!=4) return 2;
    return run(std::filesystem::u8path(argv[1]),std::filesystem::u8path(argv[2]),std::filesystem::u8path(argv[3]));
}
#endif
