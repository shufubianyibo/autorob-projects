#include "robot.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
using namespace project3;
void check(bool value) { if (!value) throw std::runtime_error("parser assertion failed"); }
std::string read(const char* path) {
    std::ifstream file(path); check(bool(file));
    std::ostringstream text; text<<file.rdbuf(); return text.str();
}
int main() {
    auto camera=parse_robot(read("robots/pan_tilt.urdf"));
    check(camera.links==std::vector<std::string>{"base_link","pan_link","tilt_link","camera_link"});
    check(camera.root==0 && camera.joints.size()==3);
    check(camera.joints[0].axis==Vector3{0,0,1});
    check(camera.joints[1].axis==Vector3{0,1,0});
    check(camera.joints[0].origin.xyz==Vector3{0,0,0.1});
    check(camera.joints[1].origin.xyz==Vector3{0,0,0.1});
    check(camera.joints[2].origin.xyz==Vector3{0.05,0,0});
    check(camera.joints[2].type=="fixed" && camera.joints[1].lower< -1.57);
    for (std::size_t i=0;i<3;++i) {
        check(camera.joints[i].parent==i && camera.joints[i].child==i+1);
        check(camera.children[i]==std::vector<std::size_t>{i});
    }
    auto defaults=parse_robot(R"(<robot><link name="child"/><link name="root"/>
      <joint name="j" type="prismatic"><parent link="root"/><child link="child"/><limit/></joint></robot>)");
    check(defaults.name=="robot" && defaults.root==1);
    check(defaults.joints[0].axis==Vector3{1,0,0});
    check(defaults.joints[0].origin.xyz==Vector3{0,0,0});
    check(defaults.joints[0].origin.rpy==Vector3{0,0,0});
    check(defaults.joints[0].lower==0 && defaults.joints[0].upper==0);
    auto numbers=parse_robot(R"(<robot><link name="a"/><link name="b"/>
      <joint name="j" type="fixed"><parent link="a"/><child link="b"/>
      <origin xyz="+1 .25 3." rpy="1e-400 -2E+0 1.5e-1"/><axis xyz="0 0 0"/><limit lower="bad"/></joint></robot>)");
    check(numbers.joints[0].origin.xyz==Vector3{1,0.25,3});
    check(numbers.joints[0].origin.rpy==Vector3{0,-2,0.15});
    auto fetch=parse_robot(read("robots/fetch/fetch.urdf"));
    check(fetch.links.size()>20 && fetch.joints.size()+1==fetch.links.size());
    check(fetch.links[fetch.root]=="base_link");
    std::cout<<"PASS: camera structure, defaults, decimal spellings, Fetch ("
             <<fetch.links.size()<<" links, "<<fetch.joints.size()<<" joints)\n";
}
