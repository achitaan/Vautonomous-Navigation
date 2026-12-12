// Rendered image tests for traffic controls and road users. Camera pose and
// scene layout are fixtures and never passed to the object detector.
#include "core/perception/model.hpp"
#include "simulation/camera.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace vd;
int main() {
    auto w=valley();
    w.props.clear();
    CameraRig rig(w);
    perception::StereoFrame s;
    s.w=480;s.h=270;
    s.disparity.assign(s.w*s.h,-1);
    std::cout<<"fixture,distance,classification,measured_m\n";
    for (std::string kind:{"red","yellow","green","stop","yield","speed30","speed40","barrier","car","person"}) {
        bool lamp=kind=="red" || kind=="green" || kind=="yellow";
        double t=kind=="red" ? 14 : kind=="yellow" ? 11 : 2;
        int matches=0;
        for (double distance:{6.,8.,10.,14.,18.,24.}) {
            std::vector<Actor> a;
            w.props.clear();
            if(kind=="car" || kind=="person") a.push_back({1,kind,{distance+2.5,-81.8,0}});
            else if(kind=="barrier") w.props={{kind,distance+2.5,-81.8,0,.5,2.4,1.25,0}};
            else w.props={{lamp ? "signal" : kind,distance+2.5,-84.6,0,
                         kind.starts_with("speed") ? .9 : 1.,.1,lamp ? 4. : 2.6,0}};
            auto f=rig.capture({0,-81.8},a,t,960,false);
            auto d=perception::detect(f,s,{});
            bool found=false;
            std::cout<<kind<<","<<distance;
            for (auto &sign:d.signs) {
                found|=sign.kind==kind;
                std::cout<<","<<sign.kind<<","<<sign.x-2.5;
            }
            for (auto &obj:d.objects) {
                found|=obj.kind==kind;
                std::cout<<","<<obj.kind<<","<<obj.x-2.5;
            }
            std::cout<<std::endl;
            if(d.signs.size()+d.objects.size()!=1) throw std::runtime_error("missing or duplicate: "+kind);
            matches+=found;
        }
        if(matches!=6) throw std::runtime_error("misclassified: "+kind);
    }
}
