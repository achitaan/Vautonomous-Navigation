#include "world.hpp"
#include <algorithm>
#include <cmath>
#include <random>
#include <numbers>
#include <iomanip>
#include <stdexcept>

namespace vd {
using std::sin, std::cos, std::hypot, std::atan2, std::clamp, std::numbers::pi;
double elevation(double x,double y) {
    // Flat southern terrace, rising wooded slopes in the north.
    double u=clamp((y+65.)/170.,0.,1.);
    return u*u*(3-2*u)*(5.8+2.9*sin(.026*x)) + .85*sin(.064*y)*u;
}
static Point pt(double x,double y){return {x,y,elevation(x,y)};}
static double distance(Point a,Point b){return hypot(a.x-b.x,a.y-b.y);}
Network cedar() {
    Network n;
    for(auto [x,y]: std::vector<std::pair<int,int>>{
        {-117,-80},{0,-80},{110,-80},{-117,0},{110,0},
        {-117,90},{0,90},{110,90},{0,-12},{12,0},{0,12},{-12,0}})
        n.nodes.push_back(pt(x,y));
    auto road=[&](int a,int b,double bend=0) {
        Road r{a,b,{}};
        auto p=n.nodes[a],q=n.nodes[b];
        double dx=q.x-p.x,dy=q.y-p.y,l=hypot(dx,dy);
        int count=int(ceil(l/3));
        for(int i=0;i<=count;i++){
            double u=double(i)/count,shift=bend*std::pow(sin(pi*u),2);
            r.points.push_back(pt(p.x+dx*u-dy/l*shift,p.y+dy*u+dx/l*shift));
        }
        n.roads.push_back(r);
    };
    road(0,1);road(1,2,7);road(3,11,-6);road(9,4,5);road(5,6,10);road(6,7,-8);
    road(0,3,-5);road(3,5,7);road(1,8);road(10,6);road(2,4,-8);road(4,7,6);
    for(int i=0;i<4;i++){
        Road r{8+i,8+(i+1)%4,{},true};
        for(int j=0;j<=12;j++) {
            double t=(i-1+j/12.)*pi/2;
            r.points.push_back(pt(12*cos(t),12*sin(t)));
        }
        n.roads.push_back(r);
    }
    n.destinations={{"Foxglove Farm",pt(-35,-81.8)},{"Valley Fuel",pt(79,-77.6)},
        {"Alder Village",pt(53,3.2)},{"Lake Haven",pt(-77,-7.35)},
        {"North Lookout",pt(69,81.4)}};
    return n;
}
static double roadDistance(Point p,const Network& n) {
    double d=1e6;
    for(auto& r:n.roads)for(auto q:r.points)d=std::min(d,distance(p,q));
    return d;
}
World valley(int seed,bool closure) {
    World w{cedar(),{}};
    auto add=[&](std::string kind,double x,double y,double width,double d,double h,double yaw=0.){
        w.props.push_back({kind,x,y,elevation(x,y),width,d,h,yaw});
    };
    std::mt19937 rng(seed);
    auto rnd=[&](double a,double b){return std::uniform_real_distribution<double>(a,b)(rng);};
    // Built-up farmstead and village, distinct rooflines for stereo matching.
    add("barn",-47,-98,18,11,7.5);add("house",-26,-96,11,10,5);
    add("house",-90,-61,10,11,5.2);add("barn",-65,-54,14,10,7);
    add("house",85,-90,16,10,5);add("barn",67,-96,10,12,6);
    for(int j=0;j<5;j++)for(int side:{-1,1}){
        double x=30+j*15;
        add("house",x,4+side*(12+rnd(1,5)),rnd(8,11),rnd(7,11),rnd(4.8,8),side==1?0:pi);
    }
    add("house",-79,-20,11,9,5.8);add("house",73,101,11,8,5);
    for(int i=0;i<820;i++){
        double x=rnd(-156,156),y=rnd(-149,144);
        if((x<-48&&x>-105&&y>9&&y<73)||roadDistance(pt(x,y),w.network)<6.3)continue;
        bool inside=false;
        for(auto& p:w.props)if(std::abs(p.x-x)<p.w/2+1&&std::abs(p.y-y)<p.d/2+1){inside=true;break;}
        if(inside)continue;
        double h=rnd(4.4,14);
        if(i%9) add("pine",x,y,h*.34,h*.34,h,rnd(0,6));
        else add("rock",x,y,h*.45,h*.3,h*.23,rnd(0,6));
    }
    for(int side:{-1,1}){
        for(double x=-112;x< -7;x+=4.0)
            add("fence",x,-80+side*(6.1+.3*sin(x/10)),3.97,.14,rnd(.9,1.3));
    }
    for(const auto& r:w.network.roads)if(r.a<8){
        for(size_t j=3;j+3<r.points.size();j+=4){
            auto a=r.points[j],b=r.points[j+1];
            double yaw=atan2(b.y-a.y,b.x-a.x);
            for(int side:{-1,1})
                add("post",a.x-side*4.32*sin(yaw),a.y+side*4.32*cos(yaw),.18,.18,rnd(.88,1.28),yaw);
        }
    }
    add("speed30",-86,-84.6,.9,.1,2.7);
    add("speed40",20,-82.6,.9,.1,2.7);
    add("speed30",97,-74.5,.9,.1,2.7,pi);
    for(int i:{1,3,4,6})for(const auto& r:w.network.roads)if(r.a==i||r.b==i){
        auto c=w.network.nodes[i],p=r.a==i?r.points[1]:r.points[r.points.size()-2];
        double t=atan2(c.y-p.y,c.x-p.x);
        add(i==1||i==4?"signal":"stop",c.x-6*cos(t)+4.6*sin(t),c.y-6*sin(t)-4.6*cos(t),1,.16,i==1||i==4?4.:2.6,t);
    }
    for(int i=0;i<4;i++){
        double t=(i-1)*pi/2;
        add("yield",18*cos(t)-4.6*sin(t),18*sin(t)+4.6*cos(t),1,.1,2.6,t+pi);
    }
    if(closure)for(int i=-1;i<=1;i++)add("barrier",28,-76.4+i*2.5,.5,2.4,1.25);
    return w;
}
const char* signal(double time,double yaw){
    double s=std::fmod(time+(std::abs(sin(yaw))>.7?12.:0.),24.);
    return s<10?"green":s<12?"yellow":"red";
}

void points(std::ostream& o,const std::vector<Point>& ps){
    o<<'[';bool sep=false;
    for(auto p:ps){if(sep)o<<',';sep=true;o<<'['<<p.x<<','<<p.y<<','<<p.z<<']';}o<<']';
}
void writeWorld(std::ostream& o,const World& w){
    o<<std::setprecision(8)<<"{\"nodes\":";points(o,w.network.nodes);
    o<<",\"roads\":[";bool sep=false;
    for(auto& r:w.network.roads){
        if(sep)o<<',';
        sep=true;o<<"{\"a\":"<<r.a<<",\"b\":"<<r.b<<",\"oneWay\":"<<(r.oneWay?"true":"false")<<",\"points\":";points(o,r.points);o<<'}';
    }
    o<<"],\"destinations\":[";sep=false;
    for(auto& d:w.network.destinations){
        if(sep)o<<',';
        sep=true;o<<"{\"name\":\""<<d.name<<"\",\"point\":["<<d.point.x<<','<<d.point.y<<','<<d.point.z<<"]}";
    }
    o<<"],\"props\":[";sep=false;
    for(auto& p:w.props){
        if(sep)o<<',';
        sep=true;o<<"{\"kind\":\""<<p.kind<<"\",\"x\":"<<p.x<<",\"y\":"<<p.y<<",\"z\":"<<p.z<<",\"w\":"<<p.w<<",\"d\":"<<p.d<<",\"h\":"<<p.h<<",\"yaw\":"<<p.yaw<<'}';
    }
    o<<"]}\n";
}
} // namespace vd
