// 答案区：建议完成自己的 Test 设计之后再读。
#include "lab.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
using namespace hunt;
const double pi=std::acos(-1.0);
void expect(bool ok,const std::string& why) { if (!ok) throw std::runtime_error(why); }
void near(double a,double b) {
    expect(std::isfinite(a)&&std::abs(a-b)<1e-8,
           "expected "+std::to_string(b)+", actual "+std::to_string(a));
}
bool rejected(const std::string& text) {
    try { (void)read_joint(text); return false; } catch (const std::exception&) { return true; }
}
Robot state_robot() {
    Robot r;
    for (const auto& [name,type]:std::vector<std::pair<std::string,std::string>>{
            {"a","prismatic"},{"b","continuous"},{"mount","fixed"}}) {
        Joint j; j.name=name; j.type=type; r.joints.push_back(j);
    }
    return r;
}
const std::string valid=R"(<robot><link name="root"/><link name="tip"/>
<joint name="a" type="prismatic"><parent link="root"/><child link="tip"/>
<limit lower="-1" upper="1"/></joint></robot>)";

int main(int argc,char** argv) {
    const int selected=argc>1?std::stoi(argv[1]):0;
    int total=0, failed=0;
    auto test=[&](int problem,const std::string& name,const std::function<void()>& body) {
        if (selected && selected!=problem) return;
        ++total;
        try { body(); std::cout<<"PASS "<<problem<<" "<<name<<'\n'; }
        catch (const std::exception& error) {
            ++failed; std::cout<<"ASSERT "<<problem<<" "<<name<<": "<<error.what()<<'\n';
        }
    };
    test(1,"rotation followed by local translation",[] {
        auto p=pose_matrix({0,0,0},quaternion_from_rpy({0,0,pi/2}));
        auto l=pose_matrix({2,0,0},{0,0,0,1});
        auto m=hunt::multiply(p,l);
        near(m[12],0); near(m[13],2); near(m[14],0);
        near(m[3],0); near(m[7],0); near(m[11],0); near(m[15],1);
    });
    test(1,"identity is a valid but insufficient test",[] {
        auto m=pose_matrix({1,2,3},{0,0,0,1});
        auto actual=hunt::multiply(identity_matrix(),m);
        for (int i=0;i<16;++i) near(actual[i],m[i]);
    });
    test(2,"prismatic axis retains magnitude",[] {
        Joint j; j.type="prismatic"; j.axis={2,0,0};
        near(local_tf(j,.3)[12],.6);
    });
    test(2,"origin rotates joint displacement",[] {
        Joint j; j.type="prismatic"; j.axis={1,0,0};
        j.origin.xyz={1,2,3}; j.origin.rpy={0,0,pi/2};
        auto m=local_tf(j,.3); near(m[12],1); near(m[13],2.3); near(m[14],3);
    });
    test(2,"fixed origin and scaled rotation axis remain correct",[] {
        Joint j; j.type="fixed"; j.origin.xyz={1,2,3};
        auto m=local_tf(j,9); near(m[12],1); near(m[13],2);
        j.type="continuous"; j.origin.xyz={0,0,0}; j.axis={0,0,4};
        m=local_tf(j,pi/2); near(m[0],0); near(m[1],1); near(m[4],-1);
    });
    test(3,"absent axis defaults to positive X",[] {
        auto j=read_joint("<joint name='j' type='prismatic'><limit/></joint>");
        near(j.axis[0],1); near(j.axis[1],0); near(j.axis[2],0);
    });
    test(3,"continuous joint requires no limit",[] {
        expect(!rejected("<joint name='j' type='continuous'/>"),"valid continuous rejected");
    });
    test(3,"bounded joint still needs limit and empty axis uses default",[] {
        expect(rejected("<joint name='j' type='revolute'/>"),"missing limit accepted");
        expect(!rejected("<joint name='j' type='fixed'/>"),"fixed rejected");
        auto j=read_joint("<joint name='j' type='continuous'><axis/><limit/></joint>");
        near(j.axis[0],1);
    });
    test(4,"new snapshot omits previously named joint",[] {
        Snapshot s; auto r=state_robot(); s.update(r,{"a","b"},{.2,.7},2,0);
        s.update(r,{"a"},{.4},3,0);
        expect(!s.positions.count("b")||s.positions.at("b")==0,"b retained old position");
        near(s.positions.at("a"),.4);
        s.update(r,{}, {},4,0);
        expect(!s.positions.count("a")||s.positions.at("a")==0,"empty input retained a");
    });
    test(4,"timestamp copied even when time goes backwards",[] {
        Snapshot s; auto r=state_robot(); s.update(r,{"a"},{.2},200,42);
        s.update(r,{"a"},{.3},199,987654321);
        expect(s.sec==199&&s.nanosec==987654321,"stamp changed");
    });
    test(4,"unknown and fixed names ignored",[] {
        Snapshot s; s.update(state_robot(),{"unknown","mount","b"},{9,8,.4},1,0);
        expect(s.positions.size()==1&&s.positions.count("b"),"unexpected names");
    });
    test(5,"world composition rotates child position",[] {
        World w; w.global=pose_matrix({1,2,0},quaternion_from_rpy({0,0,pi/2}));
        auto out=w.update({{"r","tip",pose_matrix({2,0,0},{0,0,0,1})}});
        near(out.at("r")[12],1); near(out.at("r")[13],2);
        near(out.at("tip")[12],1); near(out.at("tip")[13],4);
    });
    test(5,"latest frame replaces old edges",[] {
        World w; w.update({{"r","old",identity_matrix()}});
        auto out=w.update({{"r","new",identity_matrix()}});
        expect(out.size()==2&&out.count("r")&&out.count("new")&&!out.count("old"),"old link retained");
    });
    test(5,"branch and input order do not define root",[] {
        World w; auto t=pose_matrix({1,0,0},{0,0,0,1});
        auto out=w.update({{"a","tip",t},{"r","b",t},{"r","a",t}});
        expect(out.size()==4,"missing branch"); near(out.at("tip")[12],2);
    });
    test(6,"rejected description keeps loaded version",[] {
        Loader l; expect(l.load(valid,7),"valid rejected");
        expect(!l.load("<robot/>",8),"invalid accepted");
        expect(l.processed==8&&l.loaded==7,"loaded version is not accepted version");
        expect(l.has_robot&&l.robot.links[l.robot.root]=="root","old robot lost");
    });
    test(6,"rejected description preserves nonzero state",[] {
        Loader l; expect(l.load(valid,7),"valid rejected"); l.positions["a"]=.4;
        expect(!l.load("<robot/>",8),"invalid accepted");
        expect(l.positions.count("a"),"state cleared"); near(l.positions.at("a"),.4);
    });
    test(6,"valid replacement can recover",[] {
        Loader l; l.load(valid,7); l.load("<robot/>",8);
        expect(l.load("<robot><link name='new'/></robot>",9),"recovery failed");
        expect(l.loaded==9&&l.robot.links[l.robot.root]=="new","new model missing");
    });
    std::cout<<total-failed<<"/"<<total<<" passed\n";
    return failed?1:0;
}
