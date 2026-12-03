#include "support/reference_arm.h"
#include "t170/motion/waist_reach.h"
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <iostream>
#include <stdexcept>
using namespace t170::motion;
template<int N> Eigen::Matrix<double,1,N> row(const YAML::Node &n){Eigen::Matrix<double,1,N> v;for(int i=0;i<N;++i)v(i)=n[i].as<double>();return v;}
int main(int argc,char **argv){try {
    if(argc!=2)throw std::runtime_error("fixture directory required");
    const std::filesystem::path root=argv[1];const auto data=YAML::LoadFile((root/"cases.yaml").string());
    for(const auto &c:data["cases"]){
        const auto side=c["side"].as<std::string>();auto d=load_arm_definition((root/"Robot_Model.yaml").string(),side);
        {std::lock_guard lock(d.limits->mutex);d.limits->bounds={row<7>(data["bounds"][side]["minimum"]),row<7>(data["bounds"][side]["maximum"]),true};}
        Arm arm(d,std::make_shared<ReferenceBackend>(d));const auto start=row<7>(c["start"]);
        const auto original_guide=row<6>(c["guide"]),original_finish=row<6>(c["finish"]);
        Eigen::MatrixXd path;
        const int old_code=arm.Approach_Stroke(start,original_guide,original_finish,path,.4,.10);
        if(side=="left" && old_code==0)throw std::runtime_error("fixture no longer reproduces left failure");
        auto guide=original_guide,finish=original_finish;
        const double delta=reach_forward_delta(.22,.22,.02,.02,.30);
        guide(0)-=delta;finish(0)-=delta;
        if(std::abs((finish(0)+.22+delta)-(original_finish(0)+.22))>1e-10)
            throw std::runtime_error("waist compensation changed world hole");
        const int code=arm.Approach_Stroke(start,guide,finish,path,.4,.10);
        if(code!=0 || path.rows()<2)throw std::runtime_error(c["label"].as<std::string>()+" 20mm fallback failed");
        std::cout<<c["label"].as<std::string>()<<" original_code="<<old_code<<" compensated_code="<<code<<" approach_s="<<(path.rows()-1)*d.period<<'\n';
    }
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}
